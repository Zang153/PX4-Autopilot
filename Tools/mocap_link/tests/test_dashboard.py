from mocap_link.config import load_config
from mocap_link.dashboard import render_link, render_main
from mocap_link.mavlink_link import TelemetrySnapshot
from mocap_link.models import TimesyncStatus, VrpnStatus
from mocap_link.application import AppSnapshot
from pathlib import Path


EXAMPLE = Path(__file__).resolve().parents[1] / "config.example.yaml"


def snapshot():
    return AppSnapshot(
        config=load_config(EXAMPLE),
        vrpn=VrpnStatus(connected=True, pose_count=120),
        telemetry=TelemetrySnapshot(armed=False, ev_intended=True, ev_active=True),
        timesync=TimesyncStatus(converged=True, offset_ns=182_000, rtt_ns=4_800_000, sample_count=3),
        mocap_enabled=True,
        mocap_tx_state="ON",
        tx_count=183920,
        qgc_connected=True,
        qgc_peer="127.0.0.1:14550",
        link_stats={"upstream_rx_bytes": 24100, "upstream_tx_bytes": 18600},
        attention="ALL MONITORED CHECKS PASS",
    )


def test_main_dashboard_separates_input_output_fusion_and_qgc():
    text = render_main(snapshot(), width=118, color=False)
    for required in ("MOCAP", "TX ODOMETRY", "EV intended", "EV active", "QGC", "TIMESYNC", "VRPN"):
        assert required in text
    assert "DISARMED" in text
    assert "FLIGHT READY" not in text
    assert max(len(line) for line in text.splitlines()) <= 118


def test_narrow_dashboard_and_unavailable_residual_are_explicit():
    current = snapshot()
    current.residual_reason = "TIMESYNC not converged"
    text = render_main(current, width=76, color=False)
    assert "TIMESYNC not converged" in text
    assert max(len(line) for line in text.splitlines()) <= 76


def test_non_finite_telemetry_is_rendered_as_unavailable():
    current = snapshot()
    current.telemetry.velocity = (float("nan"),) * 3
    text = render_main(current, width=118, color=False)
    assert "Velocity m/s N/A" in text


def test_link_dashboard_shows_message_and_error_counters():
    text = render_link(snapshot(), width=100, color=False)
    assert "LINK DIAGNOSTICS" in text
    assert "QGC" in text
    assert "TIMESYNC" in text
