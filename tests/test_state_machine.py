"""Unit tests for the generic state machine and the arm's transition table."""

from __future__ import annotations

import pytest

from robot_arm.core.state_machine import InvalidTransition, StateMachine, TransitionRecord
from robot_arm.core.states import ALLOWED_TRANSITIONS, ArmState


def make_fsm(initial: ArmState = ArmState.INITIALIZING) -> StateMachine[ArmState]:
    return StateMachine(initial, ALLOWED_TRANSITIONS)


def test_every_state_has_a_transition_entry() -> None:
    assert set(ALLOWED_TRANSITIONS) == set(ArmState)


def test_happy_path() -> None:
    fsm = make_fsm()
    for state in (ArmState.HOMING, ArmState.READY, ArmState.MOVING, ArmState.READY):
        fsm.transition(state, "test")
    assert fsm.state is ArmState.READY
    assert [r.to_state for r in fsm.history] == [
        ArmState.HOMING, ArmState.READY, ArmState.MOVING, ArmState.READY,
    ]


def test_illegal_transition_raises_and_leaves_state_unchanged() -> None:
    fsm = make_fsm()
    with pytest.raises(InvalidTransition):
        fsm.transition(ArmState.MOVING, "skip homing")
    assert fsm.state is ArmState.INITIALIZING
    assert fsm.history == []


def test_fault_cannot_jump_straight_back_to_ready() -> None:
    fsm = make_fsm(ArmState.FAULT)
    assert not fsm.can_transition(ArmState.READY)
    assert fsm.can_transition(ArmState.INITIALIZING)  # recovery goes through re-init


@pytest.mark.parametrize("state", [s for s in ArmState if s is not ArmState.SHUTTING_DOWN])
def test_shutdown_is_reachable_from_every_state(state: ArmState) -> None:
    assert make_fsm(state).can_transition(ArmState.SHUTTING_DOWN)


def test_shutting_down_is_terminal() -> None:
    assert ALLOWED_TRANSITIONS[ArmState.SHUTTING_DOWN] == frozenset()


def test_listeners_are_notified_and_a_broken_one_is_contained() -> None:
    fsm = make_fsm()
    seen: list[TransitionRecord[ArmState]] = []

    def broken(record: TransitionRecord[ArmState]) -> None:
        raise RuntimeError("listener bug")

    fsm.add_listener(broken)
    fsm.add_listener(seen.append)
    fsm.transition(ArmState.HOMING, "handshake ok")

    assert fsm.state is ArmState.HOMING
    assert len(seen) == 1
    assert seen[0].from_state is ArmState.INITIALIZING
    assert seen[0].reason == "handshake ok"
