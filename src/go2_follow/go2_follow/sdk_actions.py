"""Map action names to unitree_sdk2py GO2 sport / peripheral SDK calls."""

from __future__ import annotations

from typing import Any, Callable, Dict, List, Tuple

# action_name -> (category, callable description for logging)
# Categories: sport, obstacles_avoid, vui, robot_state, motion_switcher, video

SPORT_SIMPLE: Dict[str, str] = {
    'damp': 'Damp',
    'balance_stand': 'BalanceStand',
    'stop_move': 'StopMove',
    'standup': 'StandUp',
    'stand_up': 'StandUp',
    'liedown': 'StandDown',
    'stand_down': 'StandDown',
    'lay_down': 'StandDown',
    'recovery': 'RecoveryStand',
    'recovery_stand': 'RecoveryStand',
    'sit': 'Sit',
    'rise_sit': 'RiseSit',
    'hello': 'Hello',
    'stretch': 'Stretch',
    'content': 'Content',
    'dance1': 'Dance1',
    'dance2': 'Dance2',
    'scrape': 'Scrape',
    'front_flip': 'FrontFlip',
    'front_jump': 'FrontJump',
    'front_pounce': 'FrontPounce',
    'heart': 'Heart',
    'left_flip': 'LeftFlip',
    'back_flip': 'BackFlip',
    'free_walk': 'FreeWalk',
    'static_walk': 'StaticWalk',
    'trot_run': 'TrotRun',
    'economic_gait': 'EconomicGait',
    'switch_avoid_mode': 'SwitchAvoidMode',
}

SPORT_BOOL_ON: Dict[str, str] = {
    'handstand_on': 'HandStand',
    'free_bound_on': 'FreeBound',
    'free_jump_on': 'FreeJump',
    'free_avoid_on': 'FreeAvoid',
    'walk_upright_on': 'WalkUpright',
    'cross_step_on': 'CrossStep',
    'classic_walk_on': 'ClassicWalk',
    'pose_on': 'Pose',
}

SPORT_BOOL_OFF: Dict[str, str] = {
    'handstand_off': 'HandStand',
    'free_bound_off': 'FreeBound',
    'free_jump_off': 'FreeJump',
    'free_avoid_off': 'FreeAvoid',
    'walk_upright_off': 'WalkUpright',
    'cross_step_off': 'CrossStep',
    'classic_walk_off': 'ClassicWalk',
    'pose_off': 'Pose',
}

OBSTACLES_ACTIONS = {
    'obstacles_avoid_on': ('SwitchSet', True),
    'obstacles_avoid_off': ('SwitchSet', False),
    'obstacles_remote_api_on': ('UseRemoteCommandFromApi', True),
    'obstacles_remote_api_off': ('UseRemoteCommandFromApi', False),
}

MOTION_SWITCHER_ACTIONS = {
    'motion_release': ('ReleaseMode',),
}


def list_all_actions() -> List[str]:
    names = list(SPORT_SIMPLE.keys())
    names.extend(SPORT_BOOL_ON.keys())
    names.extend(SPORT_BOOL_OFF.keys())
    names.extend(OBSTACLES_ACTIONS.keys())
    names.extend(MOTION_SWITCHER_ACTIONS.keys())
    names.extend(['speed_level', 'euler', 'obstacles_avoid_get'])
    return sorted(set(names))


def execute_action(bridge: Any, action: str, params: Dict[str, Any] | None = None) -> Tuple[bool, str]:
    """Execute a named SDK action. Returns (success, message)."""
    params = params or {}
    key = action.strip().lower().replace('-', '_')

    sport = bridge.sport
    if key in SPORT_SIMPLE:
        method = getattr(sport, SPORT_SIMPLE[key])
        code = method()
        return code == 0, f'{SPORT_SIMPLE[key]} code={code}'

    if key in SPORT_BOOL_ON:
        method = getattr(sport, SPORT_BOOL_ON[key])
        code = method(True)
        return code == 0, f'{SPORT_BOOL_ON[key]}(True) code={code}'

    if key in SPORT_BOOL_OFF:
        method = getattr(sport, SPORT_BOOL_OFF[key])
        code = method(False)
        return code == 0, f'{SPORT_BOOL_OFF[key]}(False) code={code}'

    if key == 'speed_level':
        level = int(params.get('level', params.get('data', 1)))
        code = sport.SpeedLevel(level)
        return code == 0, f'SpeedLevel({level}) code={code}'

    if key == 'euler':
        roll = float(params.get('roll', params.get('x', 0.0)))
        pitch = float(params.get('pitch', params.get('y', 0.0)))
        yaw = float(params.get('yaw', params.get('z', 0.0)))
        code = sport.Euler(roll, pitch, yaw)
        return code == 0, f'Euler({roll},{pitch},{yaw}) code={code}'

    if key in OBSTACLES_ACTIONS and bridge.obstacles_avoid is not None:
        method_name, value = OBSTACLES_ACTIONS[key]
        method = getattr(bridge.obstacles_avoid, method_name)
        code = method(value)
        return code == 0, f'ObstaclesAvoid.{method_name}({value}) code={code}'

    if key == 'obstacles_avoid_get' and bridge.obstacles_avoid is not None:
        code, enabled = bridge.obstacles_avoid.SwitchGet()
        return code == 0, f'obstacles_avoid enabled={enabled} code={code}'

    if key in MOTION_SWITCHER_ACTIONS and bridge.motion_switcher is not None:
        spec = MOTION_SWITCHER_ACTIONS[key]
        method = getattr(bridge.motion_switcher, spec[0])
        if len(spec) == 1:
            code, _ = method()
        else:
            code, _ = method(spec[1])
        return code == 0, f'MotionSwitcher.{spec[0]} code={code}'

    if key == 'motion_check' and bridge.motion_switcher is not None:
        code, result = bridge.motion_switcher.CheckMode()
        return code == 0, f'motion mode={result} code={code}'

    if key == 'motion_select' and bridge.motion_switcher is not None:
        name = str(params.get('name', 'sport'))
        code, _ = bridge.motion_switcher.SelectMode(name)
        return code == 0, f'SelectMode({name}) code={code}'

    if key == 'robot_service_list' and bridge.robot_state is not None:
        code, services = bridge.robot_state.ServiceList()
        return code == 0, f'services={services} code={code}'

    if key == 'vui_get_volume' and bridge.vui is not None:
        code, level = bridge.vui.GetVolume()
        return code == 0, f'volume={level} code={code}'

    return False, f'unknown action: {action}'