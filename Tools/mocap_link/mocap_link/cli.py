import argparse
import curses
import os
import sys
import time
from pathlib import Path

from . import __version__
from .application import MocapApplication
from .config import ConfigError, load_config
from .dashboard import render_link, render_main
from .link_hub import LinkHub
from .mavlink_link import MavlinkCodec, TimesyncTracker
from .session_log import SessionLog
from .vrpn_client import VrpnClient


def _parser():
    parser = argparse.ArgumentParser(description="Standalone VRPN to PX4 MAVLink ground link")
    parser.add_argument("--config", default=str(Path(__file__).resolve().parents[1] / "config.example.yaml"))
    parser.add_argument("--check-config", action="store_true")
    parser.add_argument("--headless", action="store_true", help="render text without curses")
    parser.add_argument("--start-mocap", action="store_true", help="request TX after a fresh disarmed heartbeat")
    parser.add_argument("--duration", type=float, default=0.0, help="stop after N seconds; 0 means until interrupted")
    parser.add_argument("--no-color", action="store_true")
    parser.add_argument("--vrpn-server")
    parser.add_argument("--vrpn-port", type=int)
    parser.add_argument("--rigid-body")
    parser.add_argument("--onewlink-ip")
    parser.add_argument("--onewlink-port", type=int)
    parser.add_argument("--qgc-listen-ip")
    parser.add_argument("--qgc-port", type=int)
    parser.add_argument("--rate-hz", type=float)
    parser.add_argument("--log-dir")
    parser.add_argument("--version", action="version", version=__version__)
    return parser


def _overrides(args):
    mapping = {
        "vrpn.server": args.vrpn_server,
        "vrpn.port": args.vrpn_port,
        "vrpn.rigid_body": args.rigid_body,
        "onewlink.upstream_ip": args.onewlink_ip,
        "onewlink.upstream_port": args.onewlink_port,
        "onewlink.qgc_listen_ip": args.qgc_listen_ip,
        "onewlink.qgc_listen_port": args.qgc_port,
        "mocap.rate_hz": args.rate_hz,
        "session.log_dir": args.log_dir,
    }
    overrides = {key: value for key, value in mapping.items() if value is not None}
    if args.no_color or os.environ.get("NO_COLOR") is not None:
        overrides["dashboard.color"] = False
    return overrides


def _summary(config):
    return "\n".join([
        f"VRPN: {config.vrpn.server}:{config.vrpn.port} rigid={config.vrpn.rigid_body} sensor={config.vrpn.sensor}",
        f"OneWLink: {config.onewlink.upstream_ip}:{config.onewlink.upstream_port}",
        f"QGC listen: {config.onewlink.qgc_listen_ip}:{config.onewlink.qgc_listen_port} | bootstrap target: {config.onewlink.qgc_target_ip}:{config.onewlink.qgc_target_port}",
        f"Mocap: {config.mocap.rate_hz:.1f} Hz estimator={config.mocap.estimator_type} lever_arm_frd_m={config.mocap.lever_arm_frd_m}",
        "PX4 route: ODOMETRY / VISION / LOCAL_NED / BODY_FRD -> vehicle_visual_odometry",
        f"Logs: {Path(config.session.log_dir).expanduser()}",
    ])


def _run_curses(app, duration, refresh_rate_hz):
    deadline = time.monotonic() + duration if duration > 0 else None

    def loop(screen):
        curses.curs_set(0)
        screen.nodelay(True)
        screen.keypad(True)
        use_color = app.config.dashboard.color and curses.has_colors()
        if use_color:
            curses.start_color()
            curses.use_default_colors()
            curses.init_pair(1, curses.COLOR_GREEN, -1)
            curses.init_pair(2, curses.COLOR_YELLOW, -1)
            curses.init_pair(3, curses.COLOR_RED, -1)
            curses.init_pair(4, curses.COLOR_CYAN, -1)
        page = "main"
        next_render = 0.0
        while app._closed is False:
            app.tick()
            key = screen.getch()
            if key in (ord("q"), ord("Q")):
                break
            if key in (ord("l"), ord("L")):
                page = "link" if page == "main" else "main"
            if key in (curses.KEY_ENTER, 10, 13):
                app.toggle_mocap()
            now = time.monotonic()
            if now >= next_render:
                next_render = now + 1.0 / refresh_rate_hz
                height, width = screen.getmaxyx()
                snapshot = app.snapshot()
                text = render_link(snapshot, width - 1) if page == "link" else render_main(snapshot, width - 1)
                screen.erase()
                for row, line in enumerate(text.splitlines()[:height]):
                    attr = 0
                    if use_color and line.startswith(" ATTENTION:"):
                        attr = curses.color_pair(1 if "PASS" in line else 3)
                    elif use_color and ("MOCAP → PX4" in line or "VEHICLE ·" in line or "LINK DIAGNOSTICS" in line):
                        attr = curses.color_pair(4)
                    try:
                        screen.addnstr(row, 0, line, width - 1, attr)
                    except curses.error:
                        pass
                screen.refresh()
            if deadline is not None and now >= deadline:
                break
            time.sleep(0.002)

    curses.wrapper(loop)


def main(argv=None):
    args = _parser().parse_args(argv)
    try:
        config = load_config(args.config, _overrides(args))
    except ConfigError as exc:
        print(f"CONFIG ERROR: {exc}", file=sys.stderr)
        return 2
    if args.check_config:
        print(_summary(config))
        return 0

    vrpn = VrpnClient(
        config.vrpn.server,
        config.vrpn.port,
        config.vrpn.rigid_body,
        config.vrpn.sensor,
        config.vrpn.stale_timeout_s,
        config.vrpn.reconnect_interval_s,
    )
    hub = LinkHub(
        config.onewlink.upstream_ip,
        config.onewlink.upstream_port,
        config.onewlink.qgc_listen_ip,
        config.onewlink.qgc_listen_port,
        config.onewlink.qgc_timeout_s,
        qgc_bootstrap=(config.onewlink.qgc_target_ip, config.onewlink.qgc_target_port),
    )
    codec = MavlinkCodec(
        config.mocap.source_system,
        config.mocap.source_component,
        config.mocap.target_system,
        config.mocap.target_component,
    )
    log = SessionLog(config.session.log_dir)
    app = MocapApplication(config, vrpn, hub, codec, TimesyncTracker(codec), log)
    try:
        print(_summary(config), flush=True)
        vrpn.start()
        app.start()
        if args.headless:
            deadline = time.monotonic() + args.duration if args.duration > 0 else None
            next_render = 0.0
            while True:
                app.tick()
                if args.start_mocap and not app.mocap_enabled:
                    app.enable_mocap()
                now = time.monotonic()
                if now >= next_render:
                    next_render = now + 1.0
                    print("\n" + render_main(app.snapshot(), 118, color=False), flush=True)
                if deadline is not None and now >= deadline:
                    break
                time.sleep(0.002)
        else:
            if args.start_mocap:
                app.enable_mocap()
            _run_curses(app, args.duration, config.dashboard.refresh_rate_hz)
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        app.close()


if __name__ == "__main__":
    raise SystemExit(main())
