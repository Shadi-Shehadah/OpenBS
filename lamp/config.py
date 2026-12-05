"""Load config/robot.yaml into typed objects (metres and radians internally)."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "config" / "robot.yaml"
# OPENBS_CONFIG overrides it, e.g. when lamp is installed by colcon away from the repo.

# Order used whenever motor angles travel as a tuple/array.
MOTORS = ("turntable", "arm", "head")
PIVOTS = ("M1", "P", "E", "R", "E1", "E2", "C", "D")
MM = 1e-3


@dataclass(frozen=True)
class LinkageGeometry:
    """Pivot positions (m) in the side-plate plane at the CAD pose; origin = strut foot."""
    pivots: dict[str, np.ndarray]
    strut_foot_height: float
    stem_length: float
    shade_length: float

    def __getitem__(self, name: str) -> np.ndarray:
        return self.pivots[name]


@dataclass(frozen=True)
class MotorConfig:
    name: str
    id: int
    min: float = -math.pi       # rad from CAD pose
    max: float = math.pi
    direction: int = 1
    cad_tick: int = 2048

    def clamp(self, angle: float) -> float:
        return min(self.max, max(self.min, angle))

    def within(self, angle: float, tol: float = 1e-9) -> bool:
        return self.min - tol <= angle <= self.max + tol


@dataclass(frozen=True)
class ServoBusConfig:
    port: str
    baudrate: int
    ticks_per_rev: int
    speed: int = 0
    acc: int = 0


@dataclass(frozen=True)
class SafetyConfig:
    max_temperature_c: float
    min_cell_voltage: float
    cells: int

    @property
    def min_pack_voltage(self) -> float:
        return self.min_cell_voltage * self.cells


@dataclass(frozen=True)
class RobotConfig:
    linkage: LinkageGeometry
    servo: ServoBusConfig
    motors: dict[str, MotorConfig]
    cams: dict[str, int]
    neutral_pose: tuple[float, ...]
    safety: SafetyConfig
    source: Path | None = field(default=None, compare=False)

    def motor(self, name: str) -> MotorConfig:
        return self.motors[name]


def load_config(path: str | Path | None = None) -> RobotConfig:
    path = Path(path or os.environ.get("OPENBS_CONFIG") or DEFAULT_PATH)
    raw = yaml.safe_load(path.read_text())

    lk = raw["linkage"]
    missing = [p for p in PIVOTS if p not in lk]
    if missing:
        raise ValueError(f"{path}: linkage is missing pivots {missing}")
    linkage = LinkageGeometry(
        pivots={p: np.array(lk[p], dtype=float) * MM for p in PIVOTS},
        strut_foot_height=lk["strut_foot_height"] * MM,
        stem_length=lk["stem_length"] * MM,
        shade_length=lk["shade_length"] * MM,
    )

    motors = {}
    for name in MOTORS:
        m = raw["motors"][name]
        motors[name] = MotorConfig(
            name=name, id=int(m["id"]),
            min=math.radians(m.get("min_deg", -180)), max=math.radians(m.get("max_deg", 180)),
            direction=int(m.get("direction", 1)), cad_tick=int(m.get("cad_tick", 2048)),
        )

    return RobotConfig(
        linkage=linkage,
        servo=ServoBusConfig(**raw["servo"]),
        motors=motors,
        cams={name: int(c["id"]) for name, c in raw.get("cams", {}).items()},
        neutral_pose=tuple(math.radians(raw["neutral_pose_deg"][n]) for n in MOTORS),
        safety=SafetyConfig(**raw["safety"]),
        source=path,
    )
