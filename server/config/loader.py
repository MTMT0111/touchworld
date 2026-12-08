from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any


@dataclass
class NetworkConfig:
    glove_ip: str = "192.168.4.10"
    glove_port: int = 5505
    host_listen_port: int = 5506
    twin_ws_port: int = 8765


@dataclass
class WorldCoreConfig:
    voxel_size_m: float = 0.10
    half_extent_m: float = 3.50
    ramp_min_deg: float = 5.0
    ramp_max_deg: float = 15.0
    step_height_thresh_m: float = 0.10
    obstacle_height_m: float = 0.40


@dataclass
class TrustGuardConfig:
    u_thresh: float = 0.45
    tau_0_sec: float = 3.0
    lambda_decay: float = 0.35


@dataclass
class InteractionConfig:
    corridor_yaw_tol_deg: float = 12.0
    hover_trigger_sec: float = 0.40
    magnet_lock_deg: float = 8.0
    ttc_horizon_sec: float = 2.0
    ttc_safe_dist_m: float = 0.85
    breadcrumb_step_m: float = 0.50
    breadcrumb_max_m: float = 150.0


@dataclass
class CalibrationConfig:
    gain_left: float = 1.00
    gain_center: float = 1.00
    gain_right: float = 1.00
    min_floor_rtp: int = 18


@dataclass
class TouchWorldConfig:
    network: NetworkConfig = field(default_factory=NetworkConfig)
    world_core: WorldCoreConfig = field(default_factory=WorldCoreConfig)
    trust_guard: TrustGuardConfig = field(default_factory=TrustGuardConfig)
    interaction: InteractionConfig = field(default_factory=InteractionConfig)
    calibration: CalibrationConfig = field(default_factory=CalibrationConfig)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _parse_scalar(raw: str) -> Any:
    text = raw.strip()
    if (text.startswith('"') and text.endswith('"')) or (
        text.startswith("'") and text.endswith("'")
    ):
        return text[1:-1]
    low = text.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if low in ("null", "~", "none"):
        return None
    try:
        if "." not in text and "e" not in low:
            return int(text)
        return float(text)
    except ValueError:
        return text


def _strip_yaml_comment(line: str) -> str:
    in_quote: str | None = None
    for idx, ch in enumerate(line):
        if ch in ('"', "'"):
            if in_quote is None:
                in_quote = ch
            elif in_quote == ch:
                in_quote = None
        elif ch == "#" and in_quote is None:
            return line[:idx]
    return line


def _parse_simple_yaml(content: str) -> dict[str, Any]:
    """Minimal pure-Python fallback parser for nested YAML key-value mappings."""
    root: dict[str, Any] = {}
    stack: list[tuple[int, dict[str, Any]]] = [(-1, root)]

    for raw_line in content.splitlines():
        cleaned = _strip_yaml_comment(raw_line).rstrip()
        if not cleaned.strip():
            continue
        indent = len(cleaned) - len(cleaned.lstrip(" "))
        stripped = cleaned.strip()
        if ":" not in stripped:
            continue
        key, val_part = stripped.split(":", 1)
        key = key.strip()
        val_str = val_part.strip()

        while len(stack) > 1 and indent <= stack[-1][0]:
            stack.pop()
        current = stack[-1][1]

        if not val_str:
            child: dict[str, Any] = {}
            current[key] = child
            stack.append((indent, child))
        else:
            current[key] = _parse_scalar(val_str)
    return root


def _parse_yaml_text(content: str) -> dict[str, Any]:
    try:
        import yaml  # type: ignore

        loaded = yaml.safe_load(content)
        return loaded if isinstance(loaded, dict) else {}
    except ImportError:
        return _parse_simple_yaml(content)


def _merge_section(dc_obj: Any, data: dict[str, Any] | None) -> None:
    if not isinstance(data, dict):
        return
    for key, val in data.items():
        if hasattr(dc_obj, key) and val is not None:
            cur = getattr(dc_obj, key)
            if isinstance(cur, bool):
                setattr(dc_obj, key, bool(val))
            elif isinstance(cur, int):
                setattr(dc_obj, key, int(round(float(val))))
            elif isinstance(cur, float):
                setattr(dc_obj, key, float(val))
            else:
                setattr(dc_obj, key, str(val))


def load_config(config_path: str | Path | None = None) -> TouchWorldConfig:
    """Load TouchWorld YAML configuration with safe dataclass defaults."""
    cfg = TouchWorldConfig()
    if config_path is None:
        path = Path(__file__).resolve().parent / "default.yaml"
    else:
        path = Path(config_path)

    if not path.exists():
        return cfg

    raw = _parse_yaml_text(path.read_text(encoding="utf-8"))
    _merge_section(cfg.network, raw.get("network"))
    _merge_section(cfg.world_core, raw.get("world_core"))
    _merge_section(cfg.trust_guard, raw.get("trust_guard"))
    _merge_section(cfg.interaction, raw.get("interaction"))
    _merge_section(cfg.calibration, raw.get("calibration"))
    return cfg
