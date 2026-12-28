#!/usr/bin/env python3
"""Ground-floor spawn + stair disconnection helpers for Habitat navmesh.

MP3D houses like JmbYfDe2QKZ ship a navmesh where the default agent pose is on
an upper floor and stair risers can remain walkable under the default climb
limit. This module:

1. Selects the ground-floor navmesh island. Default: largest island whose
   mean Y is within a band of the lowest large island. Toggle off: lowest
   mean Y among large islands.
2. Exposes the agent_max_climb used to rebake so stairs stop bridging floors.
"""

from __future__ import annotations

import math
import os
import random
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple


# Empirically: Habitat default agent_max_climb (0.2) still connects stair
# flights on JmbYfDe2QKZ; 0.15 splits floors into separate islands.
DEFAULT_AGENT_MAX_CLIMB = 0.15
DEFAULT_MIN_ISLAND_AREA_M2 = 5.0
DEFAULT_GROUND_ISLAND_BAND_M = 1.0
# Reject navmesh samples that sit too close to walls / furniture.
DEFAULT_SPAWN_CLEARANCE_M = 0.4
_OFF_VALUES = {"0", "false", "no", "off"}


def env_flag_enabled(name: str, *, default: bool = True) -> bool:
    """True unless the env var is an explicit off value. Unset → default."""
    raw = os.environ.get(name)
    if raw is None or str(raw).strip() == "":
        return bool(default)
    return str(raw).strip().lower() not in _OFF_VALUES


@dataclass(frozen=True)
class IslandInfo:
    index: int
    mean_y: float
    area: float


@dataclass(frozen=True)
class SpawnSample:
    """One candidate spawn with navmesh obstacle clearance (meters)."""

    x: float
    y: float
    z: float
    clearance_m: float


def select_ground_floor_island(
    islands: Sequence[IslandInfo],
    *,
    min_area: float = DEFAULT_MIN_ISLAND_AREA_M2,
) -> int:
    """Return the navmesh island index for the bottom floor.

    Prefer the lowest ``mean_y`` among islands with ``area >= min_area``.
    If none qualify, fall back to the globally lowest ``mean_y`` (then largest
    area as a tie-break).
    """
    if not islands:
        raise ValueError("no islands")

    eligible: List[IslandInfo] = [i for i in islands if i.area >= min_area]
    pool: Sequence[IslandInfo] = eligible if eligible else islands
    best = min(pool, key=lambda i: (i.mean_y, -i.area, i.index))
    return int(best.index)


def select_largest_ground_island(
    islands: Sequence[IslandInfo],
    *,
    min_area: float = DEFAULT_MIN_ISLAND_AREA_M2,
    band_m: float = DEFAULT_GROUND_ISLAND_BAND_M,
) -> int:
    """Return the largest island on the ground floor.

    Ground reference y0 is the lowest ``mean_y`` among islands with
    ``area >= min_area`` (or the globally lowest island if none qualify).
    Candidates are islands with ``area >= min_area`` and
    ``mean_y <= y0 + band_m``. The winner is the largest area; ties go to
    lower ``mean_y``, then lower index. If no candidate qualifies, fall back
    to ``select_ground_floor_island``.
    """
    if not islands:
        raise ValueError("no islands")

    eligible: List[IslandInfo] = [i for i in islands if i.area >= min_area]
    if eligible:
        y0 = min(i.mean_y for i in eligible)
    else:
        y0 = min(i.mean_y for i in islands)
    band = float(band_m)
    candidates = [
        i for i in islands if i.area >= min_area and i.mean_y <= y0 + band
    ]
    if not candidates:
        return select_ground_floor_island(islands, min_area=min_area)
    best = max(candidates, key=lambda i: (i.area, -i.mean_y, -i.index))
    return int(best.index)


def select_spawn_island(
    islands: Sequence[IslandInfo],
    *,
    min_area: float = DEFAULT_MIN_ISLAND_AREA_M2,
    band_m: float = DEFAULT_GROUND_ISLAND_BAND_M,
    largest_ground: Optional[bool] = None,
) -> int:
    """Choose the spawn island. ``largest_ground`` default follows the env toggle."""
    if largest_ground is None:
        largest_ground = env_flag_enabled(
            "HABITAT_SPAWN_LARGEST_GROUND_ISLAND", default=True
        )
    if largest_ground:
        return select_largest_ground_island(
            islands, min_area=min_area, band_m=band_m
        )
    return select_ground_floor_island(islands, min_area=min_area)


def summarize_islands(
    island_samples_y: Iterable[tuple[int, float]],
    island_areas: dict[int, float],
) -> List[IslandInfo]:
    """Build IslandInfo rows from (island_index, y) samples and area map."""
    buckets: dict[int, List[float]] = {}
    for idx, y in island_samples_y:
        buckets.setdefault(int(idx), []).append(float(y))
    out: List[IslandInfo] = []
    for idx, ys in buckets.items():
        if not ys:
            continue
        out.append(
            IslandInfo(
                index=idx,
                mean_y=sum(ys) / len(ys),
                area=float(island_areas.get(idx, 0.0)),
            )
        )
    return out


def select_spawn_with_clearance(
    samples: Sequence[SpawnSample],
    *,
    min_clearance_m: float = DEFAULT_SPAWN_CLEARANCE_M,
) -> SpawnSample:
    """Pick the first sample with enough clearance; else the max-clearance one.

    Empty input raises ValueError. Used by Habitat spawn after pathfinder.seed.
    """
    if not samples:
        raise ValueError("no spawn samples")
    for sample in samples:
        if float(sample.clearance_m) >= float(min_clearance_m):
            return sample
    return max(samples, key=lambda s: (float(s.clearance_m), -abs(s.x), -abs(s.z)))


def select_spawn_for_seed(
    samples: Sequence[SpawnSample],
    seed: int,
    *,
    min_clearance_m: float = DEFAULT_SPAWN_CLEARANCE_M,
) -> Tuple[SpawnSample, float]:
    """Pick a clearance-qualified spawn and a yaw from ``seed``.

    The same candidate list and seed always return the same pose. Different
    seeds index that list with ``random.Random``, so they do not all keep the
    first point that clears the threshold (which made seed 0 and seed 1 share
    a start whenever Habitat's pathfinder RNG was not actually reseeded).

    Returns ``(sample, yaw_rad)`` with yaw in ``[0, 2π)``.
    """
    if not samples:
        raise ValueError("no spawn samples")
    qualified = [s for s in samples if float(s.clearance_m) >= float(min_clearance_m)]
    pool: Sequence[SpawnSample] = qualified if qualified else samples
    rng = random.Random(int(seed))
    picked = pool[rng.randrange(len(pool))]
    yaw = float(rng.random() * (2.0 * math.pi))
    return picked, yaw


def yaw_to_habitat_quat_coeffs(yaw_rad: float) -> Tuple[float, float, float, float]:
    """Y-up yaw as habitat ``quat_from_coeffs`` order ``(x, y, z, w)``.

    ``Agent.set_state`` indexes this 4-vector. A Magnum quaternion is not
    subscriptable and crashes that path.
    """
    half = 0.5 * float(yaw_rad)
    return (0.0, math.sin(half), 0.0, math.cos(half))
