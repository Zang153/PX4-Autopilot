import subprocess
import sys
import threading
import time
from pathlib import Path

import yaml

from px4_peer import SimulatedPx4, SimulatedQgc
from vrpn_server import SimulatedVrpnServer


ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "Tools/mocap_link/mocap_link.py"
PYTHON = ROOT / ".venv/bin/python"


def test_real_cli_vrpn_to_px4_and_qgc_end_to_end(tmp_path):
    px4 = SimulatedPx4()
    px4.start()
    import socket
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    qgc_listen_port = probe.getsockname()[1]
    probe.close()
    qgc = SimulatedQgc(("127.0.0.1", qgc_listen_port))
    qgc.start()
    config = yaml.safe_load((ROOT / "Tools/mocap_link/config.example.yaml").read_text())
    config["vrpn"]["server"] = "127.0.0.1"
    config["vrpn"]["stale_timeout_s"] = 0.2
    config["onewlink"]["upstream_ip"] = "127.0.0.1"
    config["onewlink"]["upstream_port"] = px4.port
    config["onewlink"]["qgc_listen_port"] = qgc_listen_port
    config["session"]["log_dir"] = str(tmp_path / "logs")
    config_path = tmp_path / "config.yaml"
    config_path.write_text(yaml.safe_dump(config))

    stop_pose = threading.Event()
    with SimulatedVrpnServer(udp=True) as server:
        config["vrpn"]["port"] = server.port
        config_path.write_text(yaml.safe_dump(config))

        def emit():
            while not stop_pose.is_set():
                try:
                    server.emit_pose((1, 2, 3), (0, 0, 0, 1), use_udp=True)
                except (ConnectionError, TimeoutError, OSError):
                    pass
                stop_pose.wait(0.02)

        emitter = threading.Thread(target=emit, daemon=True)
        emitter.start()
        try:
            result = subprocess.run(
                [
                    str(PYTHON), str(SCRIPT),
                    "--config", str(config_path),
                    "--headless",
                    "--start-mocap",
                    "--duration", "2.5",
                ],
                cwd=ROOT,
                text=True,
                capture_output=True,
                timeout=10,
            )
        finally:
            stop_pose.set()
            emitter.join(2)
    qgc.close()
    px4.close()

    assert result.returncode == 0, result.stdout + result.stderr
    assert len(px4.odometry) > 5, result.stdout
    message = px4.odometry[0]
    assert (message.x, message.y, message.z) == (1.0, -2.0, -3.0)
    from pymavlink.dialects.v20 import common
    assert message.estimator_type == common.MAV_ESTIMATOR_TYPE_VISION
    assert qgc.heartbeat_count > 0
    assert "UAV LINK LAB" in result.stdout
    assert "TX ODOMETRY" in result.stdout
    assert "EV active" in result.stdout
    logs = list((tmp_path / "logs").glob("*.jsonl"))
    assert len(logs) == 1
    assert '"event": "tx"' in logs[0].read_text()
