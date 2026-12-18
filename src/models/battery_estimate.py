"""Charge estimate for a lithium-ion pack from the voltage its motor controllers report."""

from __future__ import annotations

import statistics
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
    charge_window_s: float = 120.0
    charge_min_span_s: float = 60.0
    charge_rise_v: float = 0.15
    rest_voltage: Optional[float] = None
    rest_history: Deque[tuple[float, float]] = field(default_factory=lambda: deque(maxlen=200))

    def update(self, now: float, voltage: float, resting: bool) -> dict:
        """Takes one sample and returns the estimate that follows from it."""
        if resting:
            self.rest_history.append((now, voltage))
            self.rest_voltage = voltage
        else:
            # a rise that spans a drive is the pack recovering from the load, not a charger
            self.rest_history.clear()
        # before the first sample at rest the loaded voltage is all we have, so the percent reads low
        rest = self.rest_voltage if self.rest_voltage is not None else voltage
        cell = rest / self.cells
        return {
            "resting_voltage_v": round(rest, 2),
            "cell_voltage_v": round(cell, 3),
            "percent": round(percent_from_cell_voltage(cell), 1),
            "is_charging": resting and self._charging(now),
            "is_full": cell >= FULL_CELL_VOLTAGE,
        }

    def _charging(self, now: float) -> bool:
        window = [(t, v) for t, v in self.rest_history if now - t <= self.charge_window_s]
        if len(window) < 6 or window[-1][0] - window[0][0] < self.charge_min_span_s:
            return False
        first = statistics.mean(v for _, v in window[:3])
        last = statistics.mean(v for _, v in window[-3:])
        return last - first >= self.charge_rise_v
