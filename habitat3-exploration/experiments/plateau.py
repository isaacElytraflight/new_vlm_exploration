"""Decide when coverage has cleared the bar and then stopped climbing."""

from __future__ import annotations


class PlateauTracker:
    """Best coverage from snapshot samples, and whether the flat window has elapsed.

    An increase of more than ``plateau_eps`` resets the window. ``plateau_stop_s``
    of 0 (or less) disables the stop. Coverage under the bar never stops the run.
    """

    def __init__(
        self,
        *,
        success_coverage: float = 0.80,
        plateau_eps: float = 0.002,
        plateau_stop_s: float = 120.0,
    ) -> None:
        self.success_coverage = float(success_coverage)
        self.plateau_eps = float(plateau_eps)
        self.plateau_stop_s = float(plateau_stop_s)
        self.best: float | None = None
        self.coverage_peak_t_s: float | None = None
        self.coverage_bar_reached_t_s: float | None = None
        self._last_material_t: float | None = None

    def reset(self) -> None:
        self.best = None
        self.coverage_peak_t_s = None
        self.coverage_bar_reached_t_s = None
        self._last_material_t = None

    def observe(self, t_s: float, coverage: float) -> None:
        t = float(t_s)
        cov = float(coverage)
        if self.coverage_bar_reached_t_s is None and cov >= self.success_coverage:
            self.coverage_bar_reached_t_s = t
        if self.best is None:
            self.best = cov
            self.coverage_peak_t_s = t
            self._last_material_t = t
            return
        if cov > self.best + self.plateau_eps:
            self.best = cov
            self.coverage_peak_t_s = t
            self._last_material_t = t
            return
        if cov > self.best:
            self.best = cov
            self.coverage_peak_t_s = t

    def should_stop(self, now_s: float) -> bool:
        if self.plateau_stop_s <= 0.0:
            return False
        if self.best is None or self._last_material_t is None:
            return False
        if self.best < self.success_coverage:
            return False
        return float(now_s) - self._last_material_t >= self.plateau_stop_s

    def detail(self, now_s: float) -> str:
        best = 0.0 if self.best is None else self.best
        flat = 0.0 if self._last_material_t is None else float(now_s) - self._last_material_t
        return f"coverage plateau: {best:.3f} for {flat:.0f} s after reaching the bar"
