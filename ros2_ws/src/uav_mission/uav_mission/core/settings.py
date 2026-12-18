from typing import Dict, Mapping

OVERRIDABLE = {
    "algorithm": "planner",
    "clearance": "planner",
    "smoothing": "planner",
    "max_speed": "path_follower",
    "tolerance": "mission_manager",
}


def node_parameters(document: Mapping, node: str) -> Dict:
    result = {}
    for section in ("/**", node):
        result.update(document.get(section, {}).get("ros__parameters", {}))
    return result


def merge_settings(
    document: Mapping, overrides: Mapping[str, str]
) -> Dict[str, Dict]:
    merged = {
        node: node_parameters(document, node) for node in document if node != "/**"
    }
    for name, text in overrides.items():
        if text == "":
            continue
        if name not in OVERRIDABLE:
            raise ValueError(f"Параметр '{name}' не можна змінити під час запуску")
        section = merged[OVERRIDABLE[name]]
        section[name] = type(section[name])(text)
    return merged
