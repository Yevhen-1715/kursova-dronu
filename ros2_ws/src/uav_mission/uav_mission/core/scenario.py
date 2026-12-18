from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Tuple

import yaml

DEFAULT_SIZE = (0.4, 0.4, 3.0)


@dataclass(frozen=True)
class Obstacle:
    name: str
    x: float
    y: float
    size: Tuple[float, float, float] = DEFAULT_SIZE
    goal: int = 0
    travelled: float = 0.0

    def should_appear(
        self, goal: Optional[int], navigating: bool, travelled: float
    ) -> bool:
        if self.goal == 0:
            return True
        return navigating and goal == self.goal and travelled >= self.travelled

    def to_sdf(self) -> str:
        size = " ".join(f"{value:g}" for value in self.size)
        geometry = f"<geometry><box><size>{size}</size></box></geometry>"
        return (
            f'<sdf version="1.9"><model name="{self.name}">'
            "<static>true</static>"
            f"<pose>{self.x:g} {self.y:g} {self.size[2] / 2:g} 0 0 0</pose>"
            '<link name="link">'
            f'<collision name="collision">{geometry}</collision>'
            f'<visual name="visual">{geometry}<material>'
            "<ambient>0.8 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse>"
            "</material></visual></link></model></sdf>"
        )


def parse_scenario(document: Optional[Dict]) -> Tuple[Obstacle, ...]:
    items = (document or {}).get("obstacles") or []
    try:
        return tuple(
            Obstacle(**{**item, "size": tuple(item.get("size", DEFAULT_SIZE))})
            for item in items
        )
    except (AttributeError, TypeError) as error:
        raise ValueError(f"Некоректний сценарій: {error}") from error


def load_scenario(path: str) -> Tuple[Obstacle, ...]:
    with Path(path).open(encoding="utf-8") as stream:
        return parse_scenario(yaml.safe_load(stream))
