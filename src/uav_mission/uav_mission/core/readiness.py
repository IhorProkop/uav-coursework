from dataclasses import dataclass
from typing import Dict, Iterable, Tuple


@dataclass(frozen=True)
class ReadinessReport:
    checks: Tuple[Tuple[str, bool], ...]

    @property
    def missing(self) -> Tuple[str, ...]:
        return tuple(name for name, passed in self.checks if not passed)

    @property
    def is_ready(self) -> bool:
        return not self.missing

    def as_dict(self) -> Dict[str, bool]:
        return dict(self.checks)


def readiness_report(checks: Iterable[Tuple[str, bool]]) -> ReadinessReport:
    collected = tuple((str(name), bool(passed)) for name, passed in checks)
    if not collected:
        raise ValueError("readiness report needs at least one check")
    return ReadinessReport(collected)
