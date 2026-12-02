"""Decide when coverage has cleared the bar and then stopped climbing."""

from __future__ import annotations


class PlateauTracker:
    """Best coverage from snapshot samples, and whether the flat window has elapsed.

    The window resets when coverage rises by more than ``plateau_eps`` above the
    coverage at the start of the current window (an anchor), not above the
    running best. A slow creep therefore resets once the cumulative gain from
    that anchor exceeds ``plateau_eps``. The stop clock does not start before
    the bar: ``should_stop`` is true only when
    ``now - max(last_material_t, coverage_bar_reached_t_s) >= plateau_stop_s``.
    ``plateau_stop_s`` of 0 (or less) disables the stop. Coverage under the bar
    never stops the run.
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
        self._anchor: float | None = None

    def reset(self) -> None:
        self.best = None
        self.coverage_peak_t_s = None
        self.coverage_bar_reached_t_s = None
        self._last_material_t = None
        self._anchor = None

    def observe(self, t_s: float, coverage: float) -> None:
        t = float(t_s)
        cov = float(coverage)
        if self.coverage_bar_reached_t_s is None and cov >= self.success_coverage:
            self.coverage_bar_reached_t_s = t
        if self.best is None or self._anchor is None or self._last_material_t is None:
            self.best = cov
            self.coverage_peak_t_s = t
            self._last_material_t = t
            self._anchor = cov
            return
        if cov > self._anchor + self.plateau_eps:
            self._anchor = cov
            self._last_material_t = t
            if cov > self.best:
                self.best = cov
                self.coverage_peak_t_s = t
            return
        if cov > self.best:
            self.best = cov
            self.coverage_peak_t_s = t

    def _window_start(self) -> float | None:
        if self._last_material_t is None:
            return None
        if self.coverage_bar_reached_t_s is None:
            return self._last_material_t
        return max(self._last_material_t, self.coverage_bar_reached_t_s)

    def should_stop(self, now_s: float) -> bool:
        if self.plateau_stop_s <= 0.0:
            return False
        if self.best is None or self.best < self.success_coverage:
            return False
        window_start = self._window_start()
        if window_start is None or self.coverage_bar_reached_t_s is None:
            return False
        return float(now_s) - window_start >= self.plateau_stop_s

    def detail(self, now_s: float) -> str:
        best = 0.0 if self.best is None else self.best
        window_start = self._window_start()
        flat = 0.0 if window_start is None else float(now_s) - window_start
        return f"coverage plateau: {best:.3f} for {flat:.0f} s after reaching the bar"
