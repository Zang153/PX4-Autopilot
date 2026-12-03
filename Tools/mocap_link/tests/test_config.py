from pathlib import Path

import pytest

from mocap_link.config import ConfigError, load_config


EXAMPLE = Path(__file__).resolve().parents[1] / "config.example.yaml"


def test_example_config_loads_expected_onewlink_and_vrpn_values():
    config = load_config(EXAMPLE)
    assert config.vrpn.server == "192.168.20.46"
    assert config.vrpn.port == 3883
    assert config.vrpn.rigid_body == "sunray_zyx"
    assert config.onewlink.upstream_ip == "192.168.2.1"
    assert config.onewlink.upstream_port == 14550
    assert config.onewlink.qgc_listen_port == 14560
    assert config.onewlink.qgc_target_port == 14561
    assert config.mocap.rate_hz == 60.0
    assert config.mocap.lever_arm_frd_m == (0.0, 0.0, -0.05)
    assert config.mocap.estimator_type == "VISION"


@pytest.mark.parametrize(
    "path,value",
    [
        ("mocap.rate_hz", 0),
        ("mocap.rate_hz", float("nan")),
        ("mocap.rate_hz", 121),
        ("vrpn.stale_timeout_s", 0),
        ("vrpn.port", 70000),
        ("mocap.lever_arm_frd_m", [0, 0]),
        ("mocap.estimator_type", "MOCAP"),
    ],
)
def test_invalid_values_are_rejected(path, value):
    with pytest.raises(ConfigError):
        load_config(EXAMPLE, overrides={path: value})
