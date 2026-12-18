"""Charge estimate for a lithium-ion pack from the voltage its motor controllers report."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Optional

# Resting voltage of one cell against charge, for a typical 18650 lithium-ion cell.
LI_ION_CURVE: list[tuple[float, float]] = [
    (3.00, 0.0),
    (3.30, 5.0),
    (3.45, 10.0),
    (3.55, 20.0),
    (3.62, 30.0),
    (3.68, 40.0),
    (3.74, 50.0),
    (3.80, 60.0),
    (3.87, 70.0),
    (3.95, 80.0),
    (4.05, 90.0),
    (4.20, 100.0),
]

FULL_CELL_VOLTAGE = 4.15

# Defaults for telling that the pack is charging. They come from a 10S pack on a dock that gives it
# about 55 W: it charged at 0.7 to 0.9 V an hour, and sat within 0.02 V an hour when parked off it.
# Against two days of that pack's readings they caught 88% of the charging, about 13 minutes after
# it began, and were wrong 0.2% of the time while parked.
CHARGE_WINDOW_S = 900.0
CHARGE_MIN_RATE_V_PER_H = 0.3
CHARGE_HOLD_S = 180.0
CHARGE_MAX_CELL_V = 4.10


def percent_from_cell_voltage(voltage: float) -> float:
    """Charge in percent for a resting cell voltage, held to 0 to 100 outside the curve."""
    if voltage <= LI_ION_CURVE[0][0]:
        return 0.0
    if voltage >= LI_ION_CURVE[-1][0]:
        return 100.0
    for (v0, p0), (v1, p1) in zip(LI_ION_CURVE, LI_ION_CURVE[1:]):
        if v0 <= voltage <= v1:
            return p0 + (p1 - p0) * (voltage - v0) / (v1 - v0)
    return 0.0


@dataclass
class BatteryEstimate:
    """Tracks the pack between samples, since charge and charging can only be read at rest.

    The voltage sags while the motors draw current, so the percent comes from the last voltage seen
    at rest. Charge current does not pass through the controllers, so charging is inferred from the
    resting voltage climbing.
    """

    cells: int = 10
    # charging is the resting voltage's trend over the last charge_window_s, fitted with a line,
    # climbing at charge_min_rate_v_per_h or more for charge_hold_s. A charger slows near full and a
    # full pack drifts back up after a small load, so nothing above charge_max_cell_v counts.
    charge_window_s: float = CHARGE_WINDOW_S
    charge_min_rate_v_per_h: float = CHARGE_MIN_RATE_V_PER_H
    charge_hold_s: float = CHARGE_HOLD_S
    charge_max_cell_v: float = CHARGE_MAX_CELL_V
    rest_voltage: Optional[float] = None
    rest_history: Deque[tuple[float, float]] = field(default_factory=deque)
    rising_since: Optional[float] = None

    def update(self, now: float, voltage: float, resting: bool) -> dict:
        """Takes one sample and returns the estimate that follows from it."""
        if resting:
            self.rest_history.append((now, voltage))
            self.rest_voltage = voltage
            while self.rest_history and now - self.rest_history[0][0] > self.charge_window_s:
                self.rest_history.popleft()
        else:
            # a rise that spans a drive is the pack recovering from the load, not a charger
            self.rest_history.clear()
            self.rising_since = None
        # before the first sample at rest the loaded voltage is all we have, so the percent reads low
        rest = self.rest_voltage if self.rest_voltage is not None else voltage
        cell = rest / self.cells
        out = {
            "resting_voltage_v": round(rest, 2),
            "cell_voltage_v": round(cell, 3),
            "percent": round(percent_from_cell_voltage(cell), 1),
            "is_charging": resting and self._charging(now, cell),
            "is_full": cell >= FULL_CELL_VOLTAGE,
        }
        # the trend is reported so charge_min_rate_v_per_h can be chosen from what a pack really does
        rate = self.rate_v_per_h()
        if rate is not None:
            out["resting_voltage_rate_v_per_h"] = round(rate, 3)
        return out

    def rate_v_per_h(self) -> Optional[float]:
        """The resting voltage's trend over the window, or None until the window is mostly full."""
        window = self.rest_history
        if len(window) < 6 or window[-1][0] - window[0][0] < 0.75 * self.charge_window_s:
            return None
        n = len(window)
        mean_t = sum(t for t, _ in window) / n
        mean_v = sum(v for _, v in window) / n
        spread = sum((t - mean_t) ** 2 for t, _ in window)
        if spread == 0:
            return None
        return sum((t - mean_t) * (v - mean_v) for t, v in window) / spread * 3600.0

    def _charging(self, now: float, cell: float) -> bool:
        rate = self.rate_v_per_h()
        if rate is None or rate < self.charge_min_rate_v_per_h or cell > self.charge_max_cell_v:
            self.rising_since = None
            return False
        if self.rising_since is None:
            self.rising_since = now
        return now - self.rising_since >= self.charge_hold_s
