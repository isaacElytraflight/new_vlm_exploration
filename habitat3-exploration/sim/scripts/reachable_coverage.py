#!/usr/bin/env python3
"""Spawn-connected reachable slice for Habitat coverage GT.

Connectivity is 4-connected on navigable top-down cells. The spawn cell is
snapped to the nearest navigable cell inside a small Chebyshev window when
the discretised pose sits on a blocked pixel.
"""

from __future__ import annotations

from collections import deque
from typing import Optional, Tuple

import numpy as np

REACHABLE_CONNECTIVITY = 4
DEFAULT_SNAP_RADIUS_CELLS = 8


def snap_navigable_cell(
    navigable: np.ndarray,
    row: int,
    col: int,
    *,
    search: int = DEFAULT_SNAP_RADIUS_CELLS,
) -> Optional[Tuple[int, int]]:
    """Return (row, col) if navigable, else the nearest navigable cell in range."""
    h, w = navigable.shape
    if 0 <= row < h and 0 <= col < w and bool(navigable[row, col]):
        return int(row), int(col)
    best = None
    best_d2 = None
    radius = max(0, int(search))
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            nr, nc = row + dr, col + dc
            if 0 <= nr < h and 0 <= nc < w and bool(navigable[nr, nc]):
                d2 = dr * dr + dc * dc
                if best_d2 is None or d2 < best_d2:
                    best_d2 = d2
                    best = (nr, nc)
    return best


def flood_fill_4(navigable: np.ndarray, row: int, col: int) -> np.ndarray:
    """4-connected component of ``navigable`` that contains (row, col)."""
    h, w = navigable.shape
    seen = np.zeros((h, w), dtype=bool)
    if not (0 <= row < h and 0 <= col < w and bool(navigable[row, col])):
        return seen
    queue = deque([(int(row), int(col))])
    seen[row, col] = True
    while queue:
        r, c = queue.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < h and 0 <= cc < w and bool(navigable[rr, cc]) and not seen[rr, cc]:
                seen[rr, cc] = True
                queue.append((rr, cc))
    return seen


def reachable_navigable_mask(
    navigable: np.ndarray,
    spawn_row: int,
    spawn_col: int,
    *,
    search: int = DEFAULT_SNAP_RADIUS_CELLS,
) -> np.ndarray:
    """Navigable cells 4-connected to the (snapped) spawn cell."""
    snapped = snap_navigable_cell(
        navigable, int(spawn_row), int(spawn_col), search=search
    )
    if snapped is None:
        return np.zeros(navigable.shape, dtype=bool)
    return flood_fill_4(navigable, snapped[0], snapped[1])


def dilate_mask_8(mask: np.ndarray) -> np.ndarray:
    """8-neighbour dilation, matching Habitat floor-area wall adjacency."""
    src = np.asarray(mask, dtype=bool)
    h, w = src.shape
    dilated = np.zeros((h, w), dtype=bool)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            r0, r1 = max(0, dr), h + min(0, dr)
            c0, c1 = max(0, dc), w + min(0, dc)
            dilated[r0:r1, c0:c1] |= src[r0 - dr : r1 - dr, c0 - dc : c1 - dc]
    return dilated


def coverage_cell_counts(
    revealed: np.ndarray,
    navigable: np.ndarray,
    *,
    spawn_row: int,
    spawn_col: int,
    reachable_only: bool,
    search: int = DEFAULT_SNAP_RADIUS_CELLS,
) -> Tuple[int, int, int, int]:
    """Return (num, den, num_total, den_total) navigable cell counts.

    ``den_total`` is every navigable cell in the slice (old GT). When
    ``reachable_only`` is true, ``den`` is the spawn-connected component and
    ``num`` is revealed cells inside that component. If the spawn cannot snap
    onto the slice, the reachable counts fall back to the full slice.
    """
    nav = np.asarray(navigable, dtype=bool)
    seen = np.asarray(revealed, dtype=bool) & nav
    den_total = int(np.count_nonzero(nav))
    num_total = int(np.count_nonzero(seen))
    if not reachable_only:
        return num_total, den_total, num_total, den_total
    mask = reachable_navigable_mask(
        nav, int(spawn_row), int(spawn_col), search=search
    )
    if not np.any(mask):
        return num_total, den_total, num_total, den_total
    den = int(np.count_nonzero(mask))
    num = int(np.count_nonzero(seen & mask))
    return num, den, num_total, den_total
