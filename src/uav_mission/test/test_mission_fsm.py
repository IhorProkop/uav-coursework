import pytest

from uav_mission.core.mission_fsm import (
    ALLOWED_TRANSITIONS,
    TERMINAL_STATES,
    InvalidTransitionError,
    MissionState,
    MissionStateMachine,
)

NOMINAL_SEQUENCE = [
    MissionState.PREARM_CHECK,
    MissionState.READY,
    MissionState.SETTING_GUIDED,
    MissionState.ARMING,
    MissionState.TAKING_OFF,
    MissionState.WAITING_FOR_PATH,
    MissionState.FOLLOWING_PATH,
    MissionState.HOLDING_AT_WAYPOINT,
    MissionState.WAITING_FOR_PATH,
    MissionState.FOLLOWING_PATH,
    MissionState.REPLANNING,
    MissionState.FOLLOWING_PATH,
    MissionState.HOLDING_AT_WAYPOINT,
    MissionState.LANDING,
    MissionState.WAITING_FOR_LANDING,
    MissionState.FINISHED,
]

AIRBORNE_STATES = [
    MissionState.TAKING_OFF,
    MissionState.WAITING_FOR_PATH,
    MissionState.FOLLOWING_PATH,
    MissionState.REPLANNING,
    MissionState.HOLDING_AT_WAYPOINT,
]


def test_machine_starts_waiting_for_system(clock):
    machine = MissionStateMachine(clock=clock)
    assert machine.state is MissionState.WAITING_FOR_SYSTEM
    assert not machine.is_terminal
    assert machine.history == ()


def test_nominal_mission_reaches_finished_state(clock):
    machine = MissionStateMachine(clock=clock)
    for state in NOMINAL_SEQUENCE:
        machine.transition_to(state)
    assert machine.state is MissionState.FINISHED
    assert machine.is_terminal
    assert len(machine.history) == len(NOMINAL_SEQUENCE)


def test_skipping_states_is_not_allowed(clock):
    machine = MissionStateMachine(clock=clock)
    with pytest.raises(InvalidTransitionError):
        machine.transition_to(MissionState.TAKING_OFF)
    assert machine.state is MissionState.WAITING_FOR_SYSTEM


def test_landing_is_not_allowed_while_following_path(clock):
    machine = MissionStateMachine(MissionState.FOLLOWING_PATH, clock)
    assert not machine.can_transition_to(MissionState.LANDING)
    with pytest.raises(InvalidTransitionError):
        machine.transition_to(MissionState.LANDING)


@pytest.mark.parametrize("state", AIRBORNE_STATES)
def test_every_airborne_state_can_switch_to_failsafe_landing(clock, state):
    machine = MissionStateMachine(state, clock)
    machine.transition_to(MissionState.FAILSAFE_LANDING, "odometry timeout")
    machine.transition_to(MissionState.FAILED)
    assert machine.is_terminal


@pytest.mark.parametrize(
    "state",
    [
        MissionState.WAITING_FOR_SYSTEM,
        MissionState.PREARM_CHECK,
        MissionState.READY,
        MissionState.SETTING_GUIDED,
        MissionState.ARMING,
    ],
)
def test_ground_states_fail_without_landing(clock, state):
    machine = MissionStateMachine(state, clock)
    assert not machine.can_transition_to(MissionState.FAILSAFE_LANDING)
    machine.transition_to(MissionState.FAILED)
    assert machine.state is MissionState.FAILED


@pytest.mark.parametrize("state", sorted(TERMINAL_STATES, key=lambda item: item.value))
def test_terminal_states_have_no_exits(clock, state):
    machine = MissionStateMachine(state, clock)
    assert machine.is_terminal
    for target in MissionState:
        assert not machine.can_transition_to(target)


def test_every_state_has_transition_rules():
    assert set(ALLOWED_TRANSITIONS) == set(MissionState)


def test_every_state_can_be_reached_from_initial_state():
    reached = {MissionState.WAITING_FOR_SYSTEM}
    pending = [MissionState.WAITING_FOR_SYSTEM]
    while pending:
        for target in ALLOWED_TRANSITIONS[pending.pop()]:
            if target not in reached:
                reached.add(target)
                pending.append(target)
    assert reached == set(MissionState)


def test_history_stores_time_states_and_reason(clock):
    machine = MissionStateMachine(clock=clock)
    clock.advance(2.5)
    change = machine.transition_to(MissionState.PREARM_CHECK, "services are ready")
    assert change.timestamp == 2.5
    assert change.previous is MissionState.WAITING_FOR_SYSTEM
    assert change.current is MissionState.PREARM_CHECK
    assert change.reason == "services are ready"
    assert machine.history == (change,)


def test_time_in_state_restarts_after_transition(clock):
    machine = MissionStateMachine(clock=clock)
    clock.advance(4.0)
    assert machine.time_in_state() == 4.0
    machine.transition_to(MissionState.PREARM_CHECK)
    clock.advance(1.5)
    assert machine.time_in_state() == 1.5


def test_readiness_only_mission_finishes_without_flight(clock):
    machine = MissionStateMachine(clock=clock)
    machine.transition_to(MissionState.PREARM_CHECK)
    machine.transition_to(MissionState.READY, "all checks passed")
    machine.transition_to(MissionState.FINISHED, "readiness scenario")
    assert machine.is_terminal
    assert not MissionStateMachine(MissionState.PREARM_CHECK, clock).can_transition_to(
        MissionState.SETTING_GUIDED
    )
