"""detail/check.py -- one strength or function check.  No CadQuery here, so the plain models can use it."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Check:
    group: str
    item: str
    case: str
    method: str
    applied: float
    allow: float
    unit: str
    factor: float

    @property
    def margin(self) -> float:
        return self.allow / (self.factor * self.applied) - 1.0 if self.applied > 0 else 99.0

    @property
    def ok(self) -> bool:
        return self.margin >= 0.0
