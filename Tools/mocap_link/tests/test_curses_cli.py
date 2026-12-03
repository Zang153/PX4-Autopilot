import fcntl
import os
import pty
import select
import struct
import subprocess
import termios
import time
from pathlib import Path

import yaml

from px4_peer import SimulatedPx4
from vrpn_server import SimulatedVrpnServer


ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "Tools/mocap_link/mocap_link.py"
PYTHON = ROOT / ".venv/bin/python"


def test_curses_main_and_link_pages_in_real_terminal(tmp_path):
    px4 = SimulatedPx4()
    px4.start()
    with SimulatedVrpnServer(udp=False) as server:
        config = yaml.safe_load((ROOT / "Tools/mocap_link/config.example.yaml").read_text())
        config["vrpn"]["server"] = "127.0.0.1"
        config["vrpn"]["port"] = server.port
        config["onewlink"]["upstream_ip"] = "127.0.0.1"
        config["onewlink"]["upstream_port"] = px4.port
        config["onewlink"]["qgc_listen_port"] = 24660
        config["onewlink"]["qgc_target_port"] = 24661
        config["session"]["log_dir"] = str(tmp_path / "logs")
        config_path = tmp_path / "config.yaml"
        config_path.write_text(yaml.safe_dump(config))

        master, slave = pty.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 40, 120, 0, 0))
        env = dict(os.environ, TERM="xterm-256color", NO_COLOR="1")
        process = subprocess.Popen(
            [str(PYTHON), str(SCRIPT), "--config", str(config_path), "--duration", "4"],
            cwd=ROOT,
            stdin=slave,
            stdout=slave,
            stderr=slave,
            env=env,
            close_fds=True,
        )
        os.close(slave)
        output = bytearray()
        started = time.monotonic()
        switched = False
        quit_sent = False
        try:
            while time.monotonic() - started < 6:
                elapsed = time.monotonic() - started
                if elapsed > 0.8 and not switched:
                    os.write(master, b"l")
                    switched = True
                if elapsed > 1.6 and not quit_sent:
                    os.write(master, b"q")
                    quit_sent = True
                readable, _, _ = select.select([master], [], [], 0.05)
                if master in readable:
                    try:
                        output.extend(os.read(master, 65535))
                    except OSError:
                        break
                if process.poll() is not None:
                    break
            if process.poll() is None:
                process.wait(2)
        finally:
            if process.poll() is None:
                process.kill()
            process.wait()
            os.close(master)
            px4.close()
    text = output.decode("utf-8", errors="replace")
    assert process.returncode == 0, text
    assert "UAV LINK LAB" in text
    assert "LINK DIAGNOSTICS" in text
