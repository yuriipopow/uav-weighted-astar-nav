from dataclasses import replace

import pytest

from uav_nav.core.mission import (
    Arm, CancelRoute, Inputs, MissionMachine, MissionSettings, MODE_GUIDED, MODE_LAND,
    PlanState, RequestPlan, SetMode, State, Takeoff, WaypointReached)

ROUTE = [(1.0, 0.0), (2.0, 0.0)]


class Simulator:

    def __init__(self, **settings):
        self.machine = MissionMachine(MissionSettings(**settings), lambda start: list(ROUTE))
        self.inputs = Inputs(now=0.0)
        self.actions = []

    def step(self, dt=0.1, **changes):
        self.inputs = replace(self.inputs, now=self.inputs.now + dt, **changes)
        actions = self.machine.step(self.inputs)
        self.actions += actions
        return actions

    @property
    def state(self):
        return self.machine.state

    def take_off(self):
        self.step(ready=True)
        self.step(mode=MODE_GUIDED)
        self.step(armed=True)
        return self.step(altitude=1.5)

    def plan_ready(self):
        self.step(plan_state=PlanState.READY, plan_request=self.machine.request)


@pytest.fixture
def sim():
    return Simulator()


def test_full_mission(sim):
    assert sim.step() == [] and sim.state is State.WAIT_READY
    sim.step(ready=True)
    assert sim.step() == [SetMode(MODE_GUIDED)]
    sim.step(mode=MODE_GUIDED)
    assert sim.step() == [Arm()]
    sim.step(armed=True)
    assert sim.step() == [Takeoff(1.5)]
    assert sim.step(altitude=1.4) == [RequestPlan(1, 0, (1.0, 0.0))]
    sim.plan_ready()
    assert sim.state is State.NAVIGATING
    actions = sim.step(position=(0.85, 0.0))
    assert actions[0] == CancelRoute()
    assert isinstance(actions[1], WaypointReached)
    assert actions[1].error == pytest.approx(0.15)
    assert sim.step(dt=0.5) == []
    assert sim.step(dt=0.6) == [RequestPlan(2, 1, (2.0, 0.0))]
    sim.plan_ready()
    sim.step(position=(2.0, 0.0))
    assert sim.step(dt=1.1) == [SetMode(MODE_LAND)]
    sim.step(mode=MODE_LAND)
    assert sim.state is State.LANDING
    sim.step(armed=False)
    assert sim.state is State.COMPLETED and sim.machine.finished
    assert sim.step() == []


def test_route_uses_start_position():
    machine = MissionMachine(MissionSettings(), lambda start: [start])
    machine.step(Inputs(now=0.0, ready=True, position=(8.1, 3.0)))
    assert machine.route == [(8.1, 3.0)]


def test_commands_are_repeated_with_interval(sim):
    sim.step(ready=True)
    assert sim.step() == [SetMode(MODE_GUIDED)]
    assert sim.step(dt=1.0) == []
    assert sim.step(dt=1.1) == [SetMode(MODE_GUIDED)]


def test_takeoff_is_not_repeated_while_climbing(sim):
    sim.step(ready=True)
    sim.step(mode=MODE_GUIDED)
    sim.step(armed=True)
    sim.step()
    assert sim.step(dt=3.0, altitude=0.8) == []


def test_blocked_route_is_replanned_after_stop(sim):
    sim.take_off()
    sim.plan_ready()
    assert sim.step(plan_state=PlanState.BLOCKED, speed=0.4) == [CancelRoute()]
    assert sim.state is State.BLOCKED
    assert sim.step() == []
    assert sim.step(speed=0.05) == [RequestPlan(2, 0, (1.0, 0.0))]
    sim.step(plan_state=PlanState.READY, plan_request=1)
    assert sim.state is State.PLANNING
    sim.step(plan_request=2)
    assert sim.state is State.NAVIGATING


def test_lidar_stop_triggers_replanning(sim):
    sim.take_off()
    sim.plan_ready()
    sim.step(obstacle_stop=True, speed=0.3)
    assert sim.state is State.BLOCKED and 'LiDAR' in sim.machine.detail


def test_next_waypoint_waits_for_full_stop(sim):
    sim.take_off()
    sim.plan_ready()
    sim.step(position=(1.0, 0.0), speed=0.4)
    assert sim.step(dt=5.0) == []
    assert sim.step(speed=0.0) == [RequestPlan(2, 1, (2.0, 0.0))]


def test_missing_route_leads_to_landing(sim):
    sim.take_off()
    sim.step(plan_state=PlanState.NOT_FOUND, plan_request=1, plan_reason='немає шляху')
    assert sim.state is State.PLANNING
    assert sim.step(dt=16.0) == [CancelRoute(), SetMode(MODE_LAND)]
    assert sim.state is State.EMERGENCY_LANDING and 'немає шляху' in sim.machine.detail
    sim.step(armed=False)
    assert sim.state is State.FAILED


def test_silent_planner_leads_to_landing(sim):
    sim.take_off()
    sim.step(dt=16.0)
    assert 'немає відповіді' in sim.machine.detail


@pytest.mark.parametrize('changes, reason', [
    ({'safe': False, 'unsafe_reason': 'Немає актуальних даних: scan'}, 'scan'),
    ({'mode': 5}, 'режиму'),
    ({'dt': 130.0}, 'ділянки'),
])
def test_emergency_landing(sim, changes, reason):
    sim.take_off()
    sim.plan_ready()
    assert SetMode(MODE_LAND) in sim.step(**changes)
    assert sim.state is State.EMERGENCY_LANDING and reason in sim.machine.detail


def test_mission_timeout():
    sim = Simulator(mission_timeout=50.0)
    sim.take_off()
    sim.step(dt=51.0)
    assert sim.state is State.EMERGENCY_LANDING and 'місії' in sim.machine.detail


def test_unexpected_disarm_fails_immediately(sim):
    sim.take_off()
    sim.plan_ready()
    sim.step(armed=False)
    assert sim.state is State.FAILED and 'роззброєння' in sim.machine.detail


def test_takeoff_timeout(sim):
    sim.step(ready=True)
    sim.step(mode=MODE_GUIDED)
    sim.step(armed=True)
    sim.step(dt=31.0)
    assert sim.state is State.EMERGENCY_LANDING


@pytest.mark.parametrize('prepare, wait, text', [
    ([], 121.0, 'не готова'),
    ([{'ready': True}], 61.0, 'GUIDED'),
    ([{'ready': True}, {'mode': MODE_GUIDED}], 61.0, 'двигунів'),
])
def test_ground_timeouts(sim, prepare, wait, text):
    sim.step(not_ready_reason='немає карти')
    for changes in prepare:
        sim.step(**changes)
    sim.step(dt=wait)
    assert sim.state is State.FAILED and text in sim.machine.detail


def test_landing_command_is_repeated_until_mode_changes(sim):
    sim.take_off()
    sim.step(safe=False, unsafe_reason='x')
    assert sim.step(dt=2.1) == [SetMode(MODE_LAND)]
    assert sim.step(dt=2.1, mode=MODE_LAND) == []


def test_landing_timeout(sim):
    sim.take_off()
    sim.step(safe=False, unsafe_reason='x')
    sim.step(dt=61.0, mode=MODE_LAND)
    assert sim.state is State.FAILED and 'посадки' in sim.machine.detail
