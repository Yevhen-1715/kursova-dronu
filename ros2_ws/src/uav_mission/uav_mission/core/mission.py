from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Dict, List, Optional, Protocol

from .geometry import Point, distance
from .route import Route

GUIDED_MODE = 4
LAND_MODE = 9

Reply = Callable[[bool, str], None]


class MissionState(Enum):
    WAITING_FOR_SYSTEM = "WAITING_FOR_SYSTEM"
    PREARM_CHECK = "PREARM_CHECK"
    SETTING_GUIDED = "SETTING_GUIDED"
    ARMING = "ARMING"
    TAKING_OFF = "TAKING_OFF"
    NAVIGATING = "NAVIGATING"
    HOLDING = "HOLDING"
    LANDING = "LANDING"
    WAITING_FOR_LANDING = "WAITING_FOR_LANDING"
    FINISHED = "FINISHED"
    FAILED = "FAILED"


TERMINAL = (MissionState.FINISHED, MissionState.FAILED)
IN_FLIGHT = (
    MissionState.TAKING_OFF,
    MissionState.NAVIGATING,
    MissionState.HOLDING,
)


class Autopilot(Protocol):
    def check_prearm(self, reply: Reply) -> None: ...

    def set_mode(self, mode: int, reply: Reply) -> None: ...

    def arm(self, reply: Reply) -> None: ...

    def take_off(self, altitude: float, reply: Reply) -> None: ...


@dataclass(frozen=True)
class MissionSettings:
    tolerance: float = 0.2
    altitude: float = 2.0
    altitude_tolerance: float = 0.2
    hold_time: float = 3.0
    retry_period: float = 2.0
    command_attempts: int = 5
    reply_timeout: float = 10.0
    system_timeout: float = 180.0
    takeoff_timeout: float = 40.0
    leg_timeout: float = 90.0
    landing_timeout: float = 60.0
    mission_timeout: float = 600.0


@dataclass(frozen=True)
class Observation:
    now: float
    system_ready: bool = False
    armed: bool = False
    flying: bool = False
    altitude: float = 0.0
    position: Optional[Point] = None
    fault: Optional[str] = None


@dataclass
class MissionProgress:
    targets: List[Point] = field(default_factory=list)
    goal_index: int = 0
    errors: List[float] = field(default_factory=list)
    failure: Optional[str] = None


class MissionController:
    def __init__(
        self,
        route: Route,
        settings: MissionSettings,
        autopilot: Autopilot,
        log: Callable[[str], None] = lambda text: None,
    ):
        self._route = route
        self._settings = settings
        self._autopilot = autopilot
        self._log = log
        self.state = MissionState.WAITING_FOR_SYSTEM
        self.progress = MissionProgress()
        self._entered_at: Optional[float] = None
        self._takeoff_at: Optional[float] = None
        self._ground = 0.0
        self._now = 0.0
        self._waiting_reply = False
        self._command_accepted = False
        self._attempts = 0
        self._retry_at = 0.0
        self._sent_at = 0.0
        self._actions: Dict[MissionState, Callable[[Observation], None]] = {
            MissionState.WAITING_FOR_SYSTEM: self._wait_for_system,
            MissionState.PREARM_CHECK: self._check_prearm,
            MissionState.SETTING_GUIDED: self._set_guided,
            MissionState.ARMING: self._arm,
            MissionState.TAKING_OFF: self._take_off,
            MissionState.NAVIGATING: self._navigate,
            MissionState.HOLDING: self._hold,
            MissionState.LANDING: self._land,
            MissionState.WAITING_FOR_LANDING: self._wait_for_landing,
        }

    @property
    def finished(self) -> bool:
        return self.state in TERMINAL

    @property
    def goal(self) -> Optional[Point]:
        if self.state is MissionState.NAVIGATING:
            return self.progress.targets[self.progress.goal_index]
        return None

    def step(self, observation: Observation) -> MissionState:
        self._now = observation.now
        if self._entered_at is None:
            self._entered_at = observation.now
        if self.state in IN_FLIGHT:
            fault = self._flight_fault(observation)
            if fault is not None:
                self.abort(fault)
        action = self._actions.get(self.state)
        if action is not None:
            action(observation)
        return self.state

    def abort(self, reason: str) -> None:
        if self.finished or self.progress.failure is not None:
            return
        self.progress.failure = reason
        self._log(f"Аварійне завершення: {reason}")
        airborne = self.state in IN_FLIGHT
        self._enter(MissionState.LANDING if airborne else MissionState.FAILED)

    def _flight_fault(self, observation: Observation) -> Optional[str]:
        if observation.fault is not None:
            return observation.fault
        if self.state is not MissionState.TAKING_OFF and not observation.armed:
            return "неочікуване роззброєння дрона"
        if (
            self._takeoff_at is not None
            and observation.now - self._takeoff_at > self._settings.mission_timeout
        ):
            return "перевищено час місії"
        return None

    def _wait_for_system(self, observation: Observation) -> None:
        if observation.system_ready and observation.position is not None:
            self._log("Автопілот, сервіси, карта і TF доступні")
            self._enter(MissionState.PREARM_CHECK)
        elif self._elapsed() > self._settings.system_timeout:
            self.abort("система не готова до польоту")

    def _check_prearm(self, observation: Observation) -> None:
        if self._elapsed() > self._settings.system_timeout:
            self.abort("автопілот не пройшов передпольотну перевірку")
        elif self._command_accepted and observation.position is not None:
            self.progress.targets = self._route.targets(observation.position)
            self._ground = observation.altitude
            x, y = observation.position
            self._log(f"Початкове положення: x={x:.3f}, y={y:.3f}")
            self._enter(MissionState.SETTING_GUIDED)
        elif not self._command_accepted:
            self._send(self._autopilot.check_prearm)

    def _set_guided(self, observation: Observation) -> None:
        self._command_stage(
            lambda reply: self._autopilot.set_mode(GUIDED_MODE, reply),
            MissionState.ARMING,
            "режим GUIDED не ввімкнено",
        )

    def _arm(self, observation: Observation) -> None:
        self._command_stage(
            self._autopilot.arm, MissionState.TAKING_OFF, "arm відхилено"
        )

    def _take_off(self, observation: Observation) -> None:
        if not self._command_accepted:
            if self._attempts >= self._settings.command_attempts:
                self.abort("команду зльоту відхилено")
                return
            self._send(
                lambda reply: self._autopilot.take_off(
                    self._settings.altitude, reply
                )
            )
            return
        if self._takeoff_at is None:
            self._takeoff_at = observation.now
        reached = (
            observation.altitude - self._ground
            >= self._settings.altitude - self._settings.altitude_tolerance
        )
        if reached:
            self._log("Задану висоту набрано")
            self._enter(MissionState.NAVIGATING)
        elif self._elapsed() > self._settings.takeoff_timeout:
            self.abort("перевищено час зльоту")

    def _navigate(self, observation: Observation) -> None:
        if observation.position is None:
            self.abort("втрачено положення дрона")
            return
        error = distance(observation.position, self.goal)
        if error <= self._settings.tolerance:
            number = self.progress.goal_index + 1
            self._log(f"Точку {number} досягнуто, відхилення {error:.3f} м")
            self._enter(MissionState.HOLDING)
        elif self._elapsed() > self._settings.leg_timeout:
            self.abort("перевищено час проходження ділянки")

    def _hold(self, observation: Observation) -> None:
        if self._elapsed() < self._settings.hold_time:
            return
        if observation.position is None:
            self.abort("втрачено положення дрона")
            return
        target = self.progress.targets[self.progress.goal_index]
        error = distance(observation.position, target)
        self.progress.errors.append(error)
        self._log(
            f"Точка {self.progress.goal_index + 1}: похибка після зупинки "
            f"{error:.3f} м"
        )
        if self.progress.goal_index + 1 < len(self.progress.targets):
            self.progress.goal_index += 1
            self._enter(MissionState.NAVIGATING)
        else:
            self._enter(MissionState.LANDING)

    def _land(self, observation: Observation) -> None:
        if not observation.armed and not observation.flying:
            self._enter(MissionState.WAITING_FOR_LANDING)
            return
        self._command_stage(
            lambda reply: self._autopilot.set_mode(LAND_MODE, reply),
            MissionState.WAITING_FOR_LANDING,
            "режим LAND не ввімкнено",
        )

    def _wait_for_landing(self, observation: Observation) -> None:
        if not observation.flying and not observation.armed:
            failed = self.progress.failure is not None
            self._log("Посадку завершено, двигуни вимкнено")
            self._enter(MissionState.FAILED if failed else MissionState.FINISHED)
        elif self._elapsed() > self._settings.landing_timeout:
            self.progress.failure = self.progress.failure or "перевищено час посадки"
            self._enter(MissionState.FAILED)

    def _command_stage(
        self, command: Callable[[Reply], None], following: MissionState, error: str
    ) -> None:
        if self._command_accepted:
            self._enter(following)
        elif self._attempts >= self._settings.command_attempts:
            self.progress.failure = self.progress.failure or error
            self._log(f"Помилка: {error}")
            self._enter(MissionState.FAILED)
        else:
            self._send(command)

    def _send(self, command: Callable[[Reply], None]) -> None:
        if self._waiting_reply:
            if self._now - self._sent_at > self._settings.reply_timeout:
                self._refused("сервіс не відповів")
            return
        if self._now < self._retry_at:
            return
        self._waiting_reply = True
        self._sent_at = self._now
        state = self.state

        def reply(success: bool, message: str) -> None:
            if self.state is not state:
                return
            if success:
                self._waiting_reply = False
                self._command_accepted = True
            else:
                self._refused(message)

        command(reply)

    def _refused(self, message: str) -> None:
        self._waiting_reply = False
        self._attempts += 1
        self._retry_at = self._now + self._settings.retry_period
        self._log(f"{self.state.value}: відмова ({message}), повтор")

    def _enter(self, state: MissionState) -> None:
        self.state = state
        self._entered_at = self._now
        self._waiting_reply = False
        self._command_accepted = False
        self._attempts = 0
        self._retry_at = 0.0
        self._log(f"Стан: {state.value}")

    def _elapsed(self) -> float:
        return self._now - self._entered_at
