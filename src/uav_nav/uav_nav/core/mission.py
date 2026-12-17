from dataclasses import dataclass
from enum import Enum

from uav_nav.core import geometry

MODE_GUIDED = 4
MODE_LAND = 9


class State(Enum):
    WAIT_READY = 'WAIT_READY'
    SET_GUIDED = 'SET_GUIDED'
    ARMING = 'ARMING'
    TAKEOFF = 'TAKEOFF'
    PLANNING = 'PLANNING'
    NAVIGATING = 'NAVIGATING'
    BLOCKED = 'BLOCKED'
    WAYPOINT_HOLD = 'WAYPOINT_HOLD'
    LANDING = 'LANDING'
    EMERGENCY_LANDING = 'EMERGENCY_LANDING'
    COMPLETED = 'COMPLETED'
    FAILED = 'FAILED'


TERMINAL_STATES = (State.COMPLETED, State.FAILED)
ROUTE_STATES = (State.PLANNING, State.NAVIGATING, State.BLOCKED, State.WAYPOINT_HOLD)
AIRBORNE_STATES = (State.TAKEOFF,) + ROUTE_STATES


class PlanState(Enum):
    NONE = 0
    READY = 1
    BLOCKED = 2
    NOT_FOUND = 3


@dataclass
class MissionSettings:
    altitude: float = 1.5
    altitude_tolerance: float = 0.15
    waypoint_tolerance: float = 0.2
    hold_time: float = 1.0
    stopped_speed: float = 0.1
    command_retry: float = 2.0
    ready_timeout: float = 120.0
    arm_timeout: float = 60.0
    takeoff_timeout: float = 30.0
    plan_timeout: float = 15.0
    leg_timeout: float = 120.0
    landing_timeout: float = 60.0
    mission_timeout: float = 600.0


@dataclass
class Inputs:

    now: float
    ready: bool = False
    not_ready_reason: str = ''
    safe: bool = True
    unsafe_reason: str = ''
    armed: bool = False
    mode: int = -1
    position: tuple = (0.0, 0.0)
    altitude: float = 0.0
    speed: float = 0.0
    plan_state: PlanState = PlanState.NONE
    plan_request: int = -1
    plan_reason: str = ''
    obstacle_stop: bool = False


@dataclass
class SetMode:
    mode: int


@dataclass
class Arm:
    pass


@dataclass
class Takeoff:
    altitude: float


@dataclass
class RequestPlan:

    request: int
    waypoint: int
    target: tuple


@dataclass
class CancelRoute:
    pass


@dataclass
class WaypointReached:
    waypoint: int
    target: tuple
    actual: tuple
    error: float


class MissionMachine:

    def __init__(self, settings, route_factory):
        self._settings = settings
        self._route_factory = route_factory
        self.state = State.WAIT_READY
        self.detail = ''
        self.route = []
        self.waypoint = 0
        self.request = 0
        self._entered = None
        self._last_command = None
        self._takeoff_time = None
        self._leg_started = None
        self._handlers = {
            State.WAIT_READY: self._wait_ready,
            State.SET_GUIDED: self._set_guided,
            State.ARMING: self._arming,
            State.TAKEOFF: self._takeoff,
            State.PLANNING: self._planning,
            State.NAVIGATING: self._navigating,
            State.BLOCKED: self._blocked,
            State.WAYPOINT_HOLD: self._waypoint_hold,
            State.LANDING: self._landing,
            State.EMERGENCY_LANDING: self._landing,
        }

    @property
    def finished(self):
        return self.state in TERMINAL_STATES

    def step(self, inputs):
        if self.finished:
            return []
        if self._entered is None:
            self._entered = inputs.now
        emergency = self._emergency_reason(inputs)
        if emergency is not None:
            return self._abort(inputs, emergency)
        return self._handlers[self.state](inputs)


    def _enter(self, state, inputs, detail=''):
        self.state = state
        self.detail = detail
        self._entered = inputs.now
        self._last_command = None

    def _elapsed(self, inputs):
        return inputs.now - self._entered

    def _repeat(self, inputs, action):
        if self._last_command is not None:
            if inputs.now - self._last_command < self._settings.command_retry:
                return []
        self._last_command = inputs.now
        return [action]

    def _emergency_reason(self, inputs):
        s = self._settings
        if self.state not in AIRBORNE_STATES:
            return None
        if not inputs.armed:
            return 'Неочікуване роззброєння дрона'
        if not inputs.safe:
            return inputs.unsafe_reason
        if inputs.now - self._takeoff_time > s.mission_timeout:
            return 'Перевищено час виконання місії'
        if self.state in ROUTE_STATES and inputs.mode != MODE_GUIDED:
            return f'Неочікувана зміна режиму польоту: {inputs.mode}'
        if self.state in ROUTE_STATES and inputs.now - self._leg_started > s.leg_timeout:
            return f'Перевищено час проходження ділянки {self.waypoint + 1}'
        return None

    def _abort(self, inputs, reason):
        if not inputs.armed:
            self._enter(State.FAILED, inputs, reason)
            return [CancelRoute()]
        self._enter(State.EMERGENCY_LANDING, inputs, reason)
        self._last_command = inputs.now
        return [CancelRoute(), SetMode(MODE_LAND)]

    def _request_plan(self, inputs):
        self.request += 1
        self._enter(State.PLANNING, inputs)
        return [RequestPlan(self.request, self.waypoint, self.route[self.waypoint])]


    def _wait_ready(self, inputs):
        if inputs.ready and inputs.safe:
            self.route = self._route_factory(inputs.position)
            self._enter(State.SET_GUIDED, inputs)
            return []
        self.detail = inputs.not_ready_reason or inputs.unsafe_reason
        if self._elapsed(inputs) > self._settings.ready_timeout:
            self._enter(State.FAILED, inputs, f'Система не готова: {self.detail}')
        return []

    def _set_guided(self, inputs):
        if inputs.mode == MODE_GUIDED:
            self._enter(State.ARMING, inputs)
            return []
        if self._elapsed(inputs) > self._settings.arm_timeout:
            self._enter(State.FAILED, inputs, 'Автопілот не перейшов у режим GUIDED')
            return []
        return self._repeat(inputs, SetMode(MODE_GUIDED))

    def _arming(self, inputs):
        if inputs.armed:
            self._enter(State.TAKEOFF, inputs)
            self._takeoff_time = inputs.now
            return []
        if self._elapsed(inputs) > self._settings.arm_timeout:
            self._enter(State.FAILED, inputs, 'Автопілот відхилив увімкнення двигунів')
            return []
        return self._repeat(inputs, Arm())

    def _takeoff(self, inputs):
        s = self._settings
        if inputs.altitude >= s.altitude - s.altitude_tolerance:
            self.waypoint = 0
            self._leg_started = inputs.now
            return self._request_plan(inputs)
        if self._elapsed(inputs) > s.takeoff_timeout:
            return self._abort(inputs, 'Перевищено час зльоту')
        if inputs.altitude > 0.3 * s.altitude:
            return []
        return self._repeat(inputs, Takeoff(s.altitude))

    def _planning(self, inputs):
        if inputs.plan_request == self.request:
            if inputs.plan_state == PlanState.READY:
                self._enter(State.NAVIGATING, inputs)
                return []
            if inputs.plan_state == PlanState.NOT_FOUND:
                self.detail = inputs.plan_reason
        if self._elapsed(inputs) > self._settings.plan_timeout:
            reason = self.detail or 'немає відповіді планувальника'
            return self._abort(inputs, f'Маршрут не побудовано: {reason}')
        return []

    def _navigating(self, inputs):
        target = self.route[self.waypoint]
        if geometry.is_reached(inputs.position, target, self._settings.waypoint_tolerance):
            error = geometry.waypoint_error(inputs.position, target)
            self._enter(State.WAYPOINT_HOLD, inputs)
            reached = WaypointReached(self.waypoint, target, inputs.position, error)
            return [CancelRoute(), reached]
        if inputs.plan_request == self.request and inputs.plan_state == PlanState.BLOCKED:
            self._enter(State.BLOCKED, inputs, inputs.plan_reason)
            return [CancelRoute()]
        if inputs.obstacle_stop:
            self._enter(State.BLOCKED, inputs, 'Перешкода перед дроном за LiDAR')
            return [CancelRoute()]
        return []

    def _blocked(self, inputs):
        if inputs.speed <= self._settings.stopped_speed:
            return self._request_plan(inputs)
        return []

    def _waypoint_hold(self, inputs):
        if inputs.speed > self._settings.stopped_speed:
            return []
        if self._elapsed(inputs) < self._settings.hold_time:
            return []
        if self.waypoint + 1 < len(self.route):
            self.waypoint += 1
            self._leg_started = inputs.now
            return self._request_plan(inputs)
        self._enter(State.LANDING, inputs)
        return self._repeat(inputs, SetMode(MODE_LAND))

    def _landing(self, inputs):
        if not inputs.armed:
            if self.state == State.EMERGENCY_LANDING:
                self._enter(State.FAILED, inputs, self.detail)
            else:
                self._enter(State.COMPLETED, inputs, self.detail)
            return []
        if self._elapsed(inputs) > self._settings.landing_timeout:
            self._enter(State.FAILED, inputs, 'Перевищено час посадки')
            return []
        if inputs.mode == MODE_LAND:
            return []
        return self._repeat(inputs, SetMode(MODE_LAND))
