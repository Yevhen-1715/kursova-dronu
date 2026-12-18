import pytest

from uav_mission.core.flight_metrics import FlightMetrics
from uav_mission.core.mission import (
    LAND_MODE,
    MissionController,
    MissionSettings,
    MissionState,
    Observation,
)
from uav_mission.core.route import Route, load_route, parse_route
from uav_mission.core.settings import merge_settings
from uav_mission.core.scenario import Obstacle, load_scenario, parse_scenario

ROUTE = Route("test", ((1, 0), (2, 0), (2, 1), (1, 1)))


class FakeVehicle:
    def __init__(self, refuse=(), silent=()):
        self.refuse, self.silent = dict(refuse), set(silent)
        self.armed = self.flying = False
        self.altitude, self.position = 0.2, (9.0, 1.5)
        self.calls = []

    def _answer(self, name, reply, action=lambda: None):
        self.calls.append(name)
        if name in self.silent:
            return
        if self.refuse.get(name, 0) > 0:
            self.refuse[name] -= 1
            reply(False, "refused")
            return
        action()
        reply(True, "")

    def check_prearm(self, reply):
        self._answer("prearm", reply)

    def set_mode(self, mode, reply):
        name = "land" if mode == LAND_MODE else "guided"
        self._answer(name, reply, self._land if name == "land" else lambda: None)

    def arm(self, reply):
        self._answer("arm", reply, lambda: setattr(self, "armed", True))

    def take_off(self, altitude, reply):
        self._answer("takeoff", reply, lambda: self._rise(altitude))

    def _rise(self, altitude):
        self.flying, self.altitude = True, 0.2 + altitude

    def _land(self):
        self.flying = self.armed = False
        self.altitude = 0.2

    def observe(self, now, **changes):
        values = dict(
            now=now, system_ready=True, armed=self.armed, flying=self.flying,
            altitude=self.altitude, position=self.position,
        )
        return Observation(**{**values, **changes})


def run(vehicle, settings=None, steps=2000, at=None, move=True, **override):
    mission = MissionController(ROUTE, settings or MissionSettings(), vehicle)
    visited = [mission.state]
    for i in range(steps):
        changes = dict(override)
        if at is not None:
            changes.update(at(mission) or {})
        state = mission.step(vehicle.observe(i * 0.1, **changes))
        if state is not visited[-1]:
            visited.append(state)
        if mission.finished:
            break
        if mission.goal is not None and move:
            vehicle.position = (mission.goal[0] + 0.05, mission.goal[1])
    return mission, visited


def test_full_mission_visits_all_points_and_lands():
    mission, visited = run(FakeVehicle())
    assert mission.state is MissionState.FINISHED
    assert visited.count(MissionState.HOLDING) == 4
    assert mission.progress.errors == pytest.approx([0.05] * 4)
    assert mission.progress.targets[0] == (8.0, 1.5)
    assert visited[-3:] == [
        MissionState.LANDING,
        MissionState.WAITING_FOR_LANDING,
        MissionState.FINISHED,
    ]


def test_refused_commands_are_repeated():
    vehicle = FakeVehicle(refuse={"prearm": 7, "arm": 2})
    mission, _ = run(vehicle)
    assert mission.state is MissionState.FINISHED
    assert vehicle.calls.count("prearm") == 8 and vehicle.calls.count("arm") == 3


@pytest.mark.parametrize("command", ["guided", "arm", "takeoff"])
def test_constant_refusal_stops_mission(command):
    mission, _ = run(FakeVehicle(refuse={command: 100}))
    assert mission.state is MissionState.FAILED and mission.progress.failure


def test_silent_service_is_treated_as_refusal():
    mission, _ = run(FakeVehicle(silent={"arm"}))
    assert mission.state is MissionState.FAILED


def test_rejected_landing_is_reported():
    mission, _ = run(FakeVehicle(refuse={"land": 100}))
    assert "LAND" in mission.progress.failure


def test_system_that_never_becomes_ready():
    mission, _ = run(FakeVehicle(), system_ready=False)
    assert mission.state is MissionState.FAILED
    mission, _ = run(FakeVehicle(refuse={"prearm": 1000}))
    assert "передпольотну" in mission.progress.failure


def fault_in(state, **changes):
    return lambda mission: changes if mission.state is state else None


@pytest.mark.parametrize(
    "state", [MissionState.TAKING_OFF, MissionState.NAVIGATING, MissionState.HOLDING]
)
def test_fault_in_flight_leads_to_landing(state):
    vehicle = FakeVehicle()
    mission, visited = run(vehicle, at=fault_in(state, fault="немає LiDAR"))
    assert mission.state is MissionState.FAILED
    assert MissionState.LANDING in visited and "land" in vehicle.calls
    assert mission.progress.failure == "немає LiDAR"


def test_unexpected_disarm():
    check = fault_in(MissionState.NAVIGATING, armed=False, flying=False)
    mission, _ = run(FakeVehicle(), at=check)
    assert "роззброєння" in mission.progress.failure


@pytest.mark.parametrize("state", [MissionState.NAVIGATING, MissionState.HOLDING])
def test_lost_position(state):
    mission, _ = run(FakeVehicle(), at=fault_in(state, position=None))
    assert "положення" in mission.progress.failure


def test_timeouts():
    mission, _ = run(FakeVehicle(), at=fault_in(MissionState.TAKING_OFF, altitude=0.2))
    assert mission.progress.failure == "перевищено час зльоту"
    mission, _ = run(FakeVehicle(), move=False)
    assert mission.progress.failure == "перевищено час проходження ділянки"
    mission, _ = run(FakeVehicle(), MissionSettings(mission_timeout=5.0))
    assert mission.progress.failure == "перевищено час місії"
    stuck = fault_in(MissionState.WAITING_FOR_LANDING, flying=True, armed=True)
    mission, _ = run(FakeVehicle(), at=stuck)
    assert mission.progress.failure == "перевищено час посадки"


def test_abort_on_ground_does_not_request_landing():
    vehicle = FakeVehicle()
    mission = MissionController(ROUTE, MissionSettings(), vehicle)
    mission.step(vehicle.observe(0.0))
    mission.abort("тест")
    mission.abort("повторно")
    assert mission.state is MissionState.FAILED and "land" not in vehicle.calls
    assert mission.progress.failure == "тест"


def test_route_parsing():
    route = parse_route({"name": "R", "points": [[1, 2]] * 4})
    assert route.targets((1.0, 1.0))[0] == (0.0, -1.0)
    for bad in ({}, {"name": "R", "points": [[1]]}, {"name": "R", "points": [[1, 2]]}, None):
        with pytest.raises(ValueError):
            parse_route(bad)


def test_config_files_match_variant_24():
    from pathlib import Path

    config = Path(__file__).resolve().parents[1] / "config"
    route = load_route(str(config / "routes" / "r10.yaml"))
    assert route.offsets == (
        (5.2, 1.4), (7.8, 0.2), (8.2, -1.1), (5.8, -0.1), (4.0, 0.8),
    )
    for path in sorted((config / "scenarios").glob("*.yaml")):
        load_scenario(str(path))


def test_scenario_rules():
    static, moving = parse_scenario(
        {"obstacles": [
            {"name": "a", "x": 1, "y": 2},
            {"name": "b", "x": 1, "y": 2, "goal": 2, "travelled": 0.3},
        ]}
    )
    assert static.should_appear(None, False, 0.0)
    assert not moving.should_appear(2, False, 1.0)
    assert not moving.should_appear(1, True, 1.0)
    assert not moving.should_appear(2, True, 0.1)
    assert moving.should_appear(2, True, 0.3)
    assert "<pose>1 2 1.5 0 0 0</pose>" in static.to_sdf()
    assert parse_scenario(None) == ()
    with pytest.raises(ValueError):
        parse_scenario({"obstacles": [{"name": "a", "colour": "red"}]})
    assert Obstacle("c", 0, 0).size == (0.4, 0.4, 3.0)


def plan(reason, length):
    return dict(
        reason=reason, length=length, time_ms=10.0, expanded=100,
        straight_moves=3, diagonal_moves=2, turns=1,
    )


def test_metrics():
    metrics = FlightMetrics()
    metrics.add_position((0, 0))
    metrics.add_obstacle_distance(0.1)
    assert metrics.summary()["duration"] is None
    metrics.start(10.0)
    for point in [(0, 0), (0.001, 0), (1, 0), (1, 1)]:
        metrics.add_position(point)
    metrics.add_obstacle_distance(0.9)
    metrics.add_obstacle_distance(1.2)
    for item in [plan("new_goal", 5.0), plan("blocked", 4.0), plan("new_goal", 3.0)]:
        metrics.add_plan(item)
    metrics.finish(70.0)
    summary = metrics.summary()
    assert summary["travelled"] == pytest.approx(2.0)
    assert summary["duration"] == 60.0
    assert summary["min_obstacle_distance"] == 0.9
    assert summary["planned_length"] == 8.0
    assert summary["replans"] == 1 and summary["expanded"] == 300
    assert FlightMetrics().summary()["min_obstacle_distance"] is None


def test_command_line_overrides_configuration_file():
    from pathlib import Path

    import yaml

    path = Path(__file__).resolve().parents[1] / "config" / "mission.yaml"
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    base = merge_settings(document, {"tolerance": ""})
    assert base["mission_manager"]["tolerance"] == 0.2
    assert base["planner"]["algorithm"] == "B"
    assert base["planner"]["clearance"] == 0.7
    assert base["path_follower"]["max_speed"] == 0.8
    assert base["path_follower"]["altitude"] == 2.0
    changed = merge_settings(document, {"tolerance": "0.4", "max_speed": "1"})
    assert changed["mission_manager"]["tolerance"] == 0.4
    assert changed["path_follower"]["max_speed"] == 1.0
    with pytest.raises(ValueError):
        merge_settings(document, {"altitude": "5"})
