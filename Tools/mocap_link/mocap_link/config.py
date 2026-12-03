import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class VrpnConfig:
    server: str
    port: int
    rigid_body: str
    sensor: int
    expected_rate_hz: float
    stale_timeout_s: float
    reconnect_interval_s: float


@dataclass(frozen=True)
class OneWLinkConfig:
    upstream_ip: str
    upstream_port: int
    qgc_listen_ip: str
    qgc_listen_port: int
    qgc_target_ip: str
    qgc_target_port: int
    qgc_timeout_s: float


@dataclass(frozen=True)
class MocapConfig:
    rate_hz: float
    estimator_type: str
    source_system: int
    source_component: int
    target_system: int
    target_component: int
    position_std_m: float
    orientation_std_rad: float
    lever_arm_frd_m: tuple[float, float, float]
    expected_ekf2_ev_ctrl: int
    require_disarmed: bool


@dataclass(frozen=True)
class DashboardConfig:
    refresh_rate_hz: float
    color: bool


@dataclass(frozen=True)
class SessionConfig:
    log_dir: str


@dataclass(frozen=True)
class AppConfig:
    vrpn: VrpnConfig
    onewlink: OneWLinkConfig
    mocap: MocapConfig
    dashboard: DashboardConfig
    session: SessionConfig


def _apply_override(data: dict[str, Any], dotted_path: str, value: Any) -> None:
    parts = dotted_path.split(".")
    target = data
    for part in parts[:-1]:
        if part not in target or not isinstance(target[part], dict):
            raise ConfigError(f"unknown configuration section: {part}")
        target = target[part]
    key = parts[-1]
    if key not in target:
        raise ConfigError(f"unknown configuration value: {dotted_path}")
    target[key] = value


def _vector3(value: Any, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ConfigError(f"{name} must contain three numbers")
    try:
        result = tuple(float(item) for item in value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{name} must contain three numbers") from exc
    if not all(math.isfinite(item) for item in result):
        raise ConfigError(f"{name} must contain finite numbers")
    return result


def _positive(value: Any, name: str, maximum: float | None = None) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{name} must be numeric") from exc
    if not math.isfinite(result) or result <= 0 or (maximum is not None and result > maximum):
        raise ConfigError(f"{name} is outside its supported range")
    return result


def _port(value: Any, name: str) -> int:
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{name} must be an integer") from exc
    if not 1 <= result <= 65535:
        raise ConfigError(f"{name} must be between 1 and 65535")
    return result


def _text(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{name} must be a non-empty string")
    return value.strip()


def load_config(path: str | Path, overrides: Mapping[str, Any] | None = None) -> AppConfig:
    config_path = Path(path).expanduser()
    try:
        raw = yaml.safe_load(config_path.read_text())
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigError(f"cannot load configuration {config_path}: {exc}") from exc
    if not isinstance(raw, dict):
        raise ConfigError("configuration root must be a mapping")
    for dotted_path, value in (overrides or {}).items():
        _apply_override(raw, dotted_path, value)
    try:
        vrpn = raw["vrpn"]
        link = raw["onewlink"]
        mocap = raw["mocap"]
        dashboard = raw["dashboard"]
        session = raw["session"]
    except (KeyError, TypeError) as exc:
        raise ConfigError(f"missing configuration section: {exc}") from exc

    estimator_type = _text(mocap.get("estimator_type"), "mocap.estimator_type").upper()
    if estimator_type != "VISION":
        raise ConfigError("mocap.estimator_type must be VISION for PX4 vehicle_visual_odometry")
    vrpn_config = VrpnConfig(
        server=_text(vrpn.get("server"), "vrpn.server"),
        port=_port(vrpn.get("port"), "vrpn.port"),
        rigid_body=_text(vrpn.get("rigid_body"), "vrpn.rigid_body"),
        sensor=int(vrpn.get("sensor", 0)),
        expected_rate_hz=_positive(vrpn.get("expected_rate_hz"), "vrpn.expected_rate_hz", 1000),
        stale_timeout_s=_positive(vrpn.get("stale_timeout_s"), "vrpn.stale_timeout_s", 10),
        reconnect_interval_s=_positive(vrpn.get("reconnect_interval_s"), "vrpn.reconnect_interval_s", 60),
    )
    link_config = OneWLinkConfig(
        upstream_ip=_text(link.get("upstream_ip"), "onewlink.upstream_ip"),
        upstream_port=_port(link.get("upstream_port"), "onewlink.upstream_port"),
        qgc_listen_ip=_text(link.get("qgc_listen_ip"), "onewlink.qgc_listen_ip"),
        qgc_listen_port=_port(link.get("qgc_listen_port"), "onewlink.qgc_listen_port"),
        qgc_target_ip=_text(link.get("qgc_target_ip"), "onewlink.qgc_target_ip"),
        qgc_target_port=_port(link.get("qgc_target_port"), "onewlink.qgc_target_port"),
        qgc_timeout_s=_positive(link.get("qgc_timeout_s"), "onewlink.qgc_timeout_s", 120),
    )
    mocap_config = MocapConfig(
        rate_hz=_positive(mocap.get("rate_hz"), "mocap.rate_hz", 120),
        estimator_type=estimator_type,
        source_system=int(mocap.get("source_system", 255)),
        source_component=int(mocap.get("source_component", 190)),
        target_system=int(mocap.get("target_system", 1)),
        target_component=int(mocap.get("target_component", 1)),
        position_std_m=_positive(mocap.get("position_std_m"), "mocap.position_std_m", 100),
        orientation_std_rad=_positive(mocap.get("orientation_std_rad"), "mocap.orientation_std_rad", 10),
        lever_arm_frd_m=_vector3(mocap.get("lever_arm_frd_m"), "mocap.lever_arm_frd_m"),
        expected_ekf2_ev_ctrl=int(mocap.get("expected_ekf2_ev_ctrl", 11)),
        require_disarmed=bool(mocap.get("require_disarmed", True)),
    )
    dashboard_config = DashboardConfig(
        refresh_rate_hz=_positive(dashboard.get("refresh_rate_hz"), "dashboard.refresh_rate_hz", 30),
        color=bool(dashboard.get("color", True)),
    )
    session_config = SessionConfig(log_dir=_text(session.get("log_dir"), "session.log_dir"))
    return AppConfig(vrpn_config, link_config, mocap_config, dashboard_config, session_config)
