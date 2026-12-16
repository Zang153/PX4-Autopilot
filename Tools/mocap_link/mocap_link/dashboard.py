import math

from .transform import yaw_degrees_wxyz


def _number(value, format_spec=".3f"):
    if value is None or (isinstance(value, float) and not math.isfinite(value)):
        return "N/A"
    return format(value, format_spec)


def _vector(values, format_spec=".3f"):
    if values is None or any(not math.isfinite(value) for value in values):
        return "N/A"
    return " ".join(format(value, format_spec) for value in values)


def _age(now_ns, last_ns):
    if not last_ns:
        return "N/A"
    return f"{max(0, now_ns - last_ns) / 1e6:.0f} ms"


def _bool(value, yes="YES", no="NO"):
    return "N/A" if value is None else yes if value else no


def _clip(lines, width):
    return [line[:width].rstrip() for line in lines]


def _columns(left, right, width, gap=3):
    if width < 100:
        return left + [""] + right
    left_width = (width - gap) // 2
    rows = []
    for index in range(max(len(left), len(right))):
        l = left[index] if index < len(left) else ""
        r = right[index] if index < len(right) else ""
        rows.append(l.ljust(left_width)[:left_width] + " " * gap + r)
    return rows


def render_main(snapshot, width=110, color=False):
    width = max(40, width)
    config = snapshot.config
    telemetry = snapshot.telemetry
    converted = snapshot.last_converted
    armed = "ARMED" if telemetry.armed else "DISARMED" if telemetry.armed is not None else "ARM STATE N/A"
    heartbeat_age = _age(snapshot.now_monotonic_ns, telemetry.heartbeat_last_ns)
    lines = [
        f" UAV LINK LAB | {armed} | MODE {telemetry.custom_mode} | MOCAP TX: {snapshot.mocap_tx_state}",
        f" ATTENTION: {snapshot.attention}",
        "",
        f" VRPN {'CONNECTED' if snapshot.vrpn.connected else 'OFFLINE'} {snapshot.vrpn_rate_hz:.1f} Hz | TX {snapshot.tx_rate_hz:.1f} Hz | FC {heartbeat_age} | EV {'ACTIVE' if telemetry.ev_active else 'INACTIVE' if telemetry.ev_active is not None else 'N/A'} | QGC {'CONNECTED' if snapshot.qgc_connected else 'OFFLINE'}",
        "",
    ]
    left = [
        "MOCAP → PX4 · BEFORE EKF",
        f"Server    {config.vrpn.server}:{config.vrpn.port}" if config else "Server    N/A",
        f"Rigid     {config.vrpn.rigid_body if config else 'N/A'}",
        f"Input     {snapshot.vrpn_rate_hz:.1f} Hz  poses {snapshot.vrpn.pose_count}",
        f"Sample    {_age(snapshot.now_monotonic_ns, converted.arrival_monotonic_ns) if converted else 'N/A'}",
        f"TX ODOMETRY  {snapshot.tx_rate_hz:.1f} Hz  seq {snapshot.tx_count}",
        f"Invalid    {snapshot.invalid_pose_count}  skipped {snapshot.dropped_count}",
    ]
    if converted:
        left.extend([
            f"NED X/Y/Z  {_vector(converted.position)} m",
            f"Yaw        {yaw_degrees_wxyz(converted.orientation_wxyz):.1f} deg",
        ])
    else:
        left.append("NED/Yaw    N/A")
    right = [
        "VEHICLE · AFTER EKF",
        f"Position m   {_vector(telemetry.position)}",
        f"Velocity m/s {_vector(telemetry.velocity)}",
        f"RPY deg      {_vector(telemetry.rpy_deg, '.1f')}",
        f"Rates rad/s  {_vector(telemetry.rates)}",
        f"EV intended  {_bool(telemetry.ev_intended)}",
        f"EV active    {_bool(telemetry.ev_active)}",
        f"Solution     0x{telemetry.solution_status_flags:04x}",
        f"Battery      {_number(telemetry.battery_remaining, '.0f')} %" if telemetry.battery_remaining is not None else "Battery      N/A",
    ]
    lines.extend(_columns(left, right, width))
    lines.append("")
    if snapshot.residual_position is not None:
        lines.append(f" RESIDUAL · MEASUREMENT - EKF | ΔXYZ {_vector(snapshot.residual_position)} m | ΔYaw {_number(snapshot.residual_yaw_deg, '.1f')} deg")
    else:
        lines.append(f" RESIDUAL · N/A | {snapshot.residual_reason}")
    rx_kib = snapshot.link_stats.get("upstream_rx_bytes", 0) / 1000
    tx_kib = snapshot.link_stats.get("upstream_tx_bytes", 0) / 1000
    lines.extend([
        f" LINK | OneWLink {config.onewlink.upstream_ip}:{config.onewlink.upstream_port} | RX {rx_kib:.1f} kB | TX {tx_kib:.1f} kB" if config else " LINK",
        f" TIMESYNC {'converged' if snapshot.timesync.converged else 'NOT CONVERGED'} | offset {snapshot.timesync.offset_ns / 1000:.1f} μs | RTT {snapshot.timesync.rtt_ns / 1e6:.1f} ms",
        f" QGC {snapshot.qgc_peer or 'offline'}",
        "",
        " Enter: start/stop mocap TX | L: link details | Q: quit",
    ])
    return "\n".join(_clip(lines, width))


def render_link(snapshot, width=100, color=False):
    width = max(40, width)
    telemetry = snapshot.telemetry
    lines = [
        " LINK DIAGNOSTICS",
        f" QGC: {snapshot.qgc_peer or 'offline'}",
        f" TIMESYNC: {'converged' if snapshot.timesync.converged else 'not converged'} | samples {snapshot.timesync.sample_count} | RTT {snapshot.timesync.rtt_ns / 1e6:.2f} ms | offset {snapshot.timesync.offset_ns / 1000:.1f} μs",
        "",
        " MESSAGE                 COUNT    LAST AGE",
    ]
    for name, count in sorted(telemetry.message_counts.items()):
        lines.append(f" {name:<24} {count:>8}    {_age(snapshot.now_monotonic_ns, telemetry.last_message_ns.get(name, 0))}")
    lines.extend([
        "",
        f" COUNTERS | {snapshot.link_stats}",
        "",
        " L: main panel | Q: quit",
    ])
    return "\n".join(_clip(lines, width))
