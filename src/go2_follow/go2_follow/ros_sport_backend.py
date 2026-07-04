"""GO2 sport commands via ROS /api/sport/request (no SDK DDS init)."""

from __future__ import annotations

import json
from typing import Any, Optional

from rclpy.node import Node
from unitree_api.msg import Request

from unitree_sdk2py.go2.sport import sport_api as api


class RosSportBackend:
    """Mirror SportClient method names; publish unitree_api Request messages."""

    def __init__(self, node: Node, topic: str = '/api/sport/request'):
        self._node = node
        self._pub = node.create_publisher(Request, topic, 10)

    def _call(self, api_id: int, params: Optional[dict] = None) -> int:
        req = Request()
        req.header.identity.api_id = api_id
        if params is not None:
            req.parameter = json.dumps(params)
        self._pub.publish(req)
        return 0

    def _call_no_reply(self, api_id: int, params: dict) -> int:
        return self._call(api_id, params)

    def Damp(self) -> int:
        return self._call(api.SPORT_API_ID_DAMP)

    def BalanceStand(self) -> int:
        return self._call(api.SPORT_API_ID_BALANCESTAND)

    def StopMove(self) -> int:
        return self._call(api.SPORT_API_ID_STOPMOVE)

    def StandUp(self) -> int:
        return self._call(api.SPORT_API_ID_STANDUP)

    def StandDown(self) -> int:
        return self._call(api.SPORT_API_ID_STANDDOWN)

    def RecoveryStand(self) -> int:
        return self._call(api.SPORT_API_ID_RECOVERYSTAND)

    def Euler(self, roll: float, pitch: float, yaw: float) -> int:
        return self._call(api.SPORT_API_ID_EULER, {'x': roll, 'y': pitch, 'z': yaw})

    def Move(self, vx: float, vy: float, vyaw: float) -> int:
        return self._call_no_reply(api.SPORT_API_ID_MOVE, {'x': vx, 'y': vy, 'z': vyaw})

    def Sit(self) -> int:
        return self._call(api.SPORT_API_ID_SIT)

    def RiseSit(self) -> int:
        return self._call(api.SPORT_API_ID_RISESIT)

    def SpeedLevel(self, level: int) -> int:
        return self._call(api.SPORT_API_ID_SPEEDLEVEL, {'data': level})

    def Hello(self) -> int:
        return self._call(api.SPORT_API_ID_HELLO)

    def Stretch(self) -> int:
        return self._call(api.SPORT_API_ID_STRETCH)

    def Content(self) -> int:
        return self._call(api.SPORT_API_ID_CONTENT)

    def Dance1(self) -> int:
        return self._call(api.SPORT_API_ID_DANCE1)

    def Dance2(self) -> int:
        return self._call(api.SPORT_API_ID_DANCE2)

    def SwitchJoystick(self, on: bool) -> int:
        return self._call(api.SPORT_API_ID_SWITCHJOYSTICK, {'data': on})

    def Pose(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_POSE, {'data': flag})

    def Scrape(self) -> int:
        return self._call(api.SPORT_API_ID_SCRAPE)

    def FrontFlip(self) -> int:
        return self._call(api.SPORT_API_ID_FRONTFLIP)

    def FrontJump(self) -> int:
        return self._call(api.SPORT_API_ID_FRONTJUMP)

    def FrontPounce(self) -> int:
        return self._call(api.SPORT_API_ID_FRONTPOUNCE)

    def Heart(self) -> int:
        return self._call(api.SPORT_API_ID_HEART)

    def LeftFlip(self) -> int:
        return self._call(api.SPORT_API_ID_LEFTFLIP)

    def BackFlip(self) -> int:
        return self._call(api.SPORT_API_ID_BACKFLIP)

    def FreeWalk(self) -> int:
        return self._call(api.SPORT_API_ID_FREEWALK)

    def FreeBound(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_FREEBOUND, {'data': flag})

    def FreeJump(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_FREEJUMP, {'data': flag})

    def FreeAvoid(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_FREEAVOID, {'data': flag})

    def WalkUpright(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_WALKUPRIGHT, {'data': flag})

    def CrossStep(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_CROSSSTEP, {'data': flag})

    def StaticWalk(self) -> int:
        return self._call(api.SPORT_API_ID_STATICWALK)

    def TrotRun(self) -> int:
        return self._call(api.SPORT_API_ID_TROTRUN)

    def EconomicGait(self) -> int:
        return self._call(api.SPORT_API_ID_ECONOMICGAIT)

    def HandStand(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_HANDSTAND, {'data': flag})

    def ClassicWalk(self, flag: bool) -> int:
        return self._call(api.SPORT_API_ID_CLASSICWALK, {'data': flag})

    def SwitchAvoidMode(self) -> int:
        return self._call(api.SPORT_API_ID_SWITCHAVOIDMODE)

    def Idle(self) -> int:
        return self._call(0)


class RosSdkClients:
    """Minimal client bundle for execute_action() in ROS transport mode."""

    def __init__(self, node: Node):
        self.sport = RosSportBackend(node)
        self.motion_switcher = None
        self.obstacles_avoid = None
        self.robot_state = None
        self.vui = None
        self.video = None