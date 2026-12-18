from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import yaml

from .geometry import Point

MIN_POINTS = 4


@dataclass(frozen=True)
class Route:
    name: str
    offsets: Tuple[Point, ...]

    def targets(self, start: Point) -> List[Point]:
        return [(start[0] - dx, start[1] - dy) for dx, dy in self.offsets]


def parse_route(document: Dict) -> Route:
    try:
        name = str(document["name"])
        offsets = tuple((float(x), float(y)) for x, y in document["points"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"Некоректний опис маршруту: {error!r}") from error
    if len(offsets) < MIN_POINTS:
        raise ValueError(f"Маршрут має містити не менше {MIN_POINTS} точок")
    return Route(name, offsets)


def load_route(path: str) -> Route:
    with Path(path).open(encoding="utf-8") as stream:
        return parse_route(yaml.safe_load(stream))
