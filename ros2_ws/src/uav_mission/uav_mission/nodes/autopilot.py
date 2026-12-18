from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from std_srvs.srv import Trigger

from ..core.mission import Reply


class ArduPilotClient:
    def __init__(self, node):
        self._prearm = node.create_client(Trigger, "/ap/v1/prearm_check")
        self._mode = node.create_client(ModeSwitch, "/ap/v1/mode_switch")
        self._arm = node.create_client(ArmMotors, "/ap/v1/arm_motors")
        self._takeoff = node.create_client(
            Takeoff, "/ap/v1/experimental/takeoff"
        )

    def ready(self) -> bool:
        clients = (self._prearm, self._mode, self._arm, self._takeoff)
        return all(client.service_is_ready() for client in clients)

    def check_prearm(self, reply: Reply) -> None:
        self._call(
            self._prearm, Trigger.Request(),
            lambda response: (response.success, response.message), reply,
        )

    def set_mode(self, mode: int, reply: Reply) -> None:
        self._call(
            self._mode, ModeSwitch.Request(mode=mode),
            lambda response: (
                response.status and response.curr_mode == mode,
                f"поточний режим {response.curr_mode}",
            ),
            reply,
        )

    def arm(self, reply: Reply) -> None:
        self._call(
            self._arm, ArmMotors.Request(arm=True),
            lambda response: (response.result, ""), reply,
        )

    def take_off(self, altitude: float, reply: Reply) -> None:
        self._call(
            self._takeoff, Takeoff.Request(alt=float(altitude)),
            lambda response: (response.status, ""), reply,
        )

    @staticmethod
    def _call(client, request, unpack, reply: Reply) -> None:
        def on_done(future):
            try:
                success, message = unpack(future.result())
            except Exception as error:
                success, message = False, str(error)
            reply(bool(success), message)

        client.call_async(request).add_done_callback(on_done)
