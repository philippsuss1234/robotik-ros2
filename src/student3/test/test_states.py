import unittest

from project_control.states import Event, State, StateLogic


class TestStateLogic(unittest.TestCase):
    def test_complete_pick_and_place_cycle(self):
        logic = StateLogic()
        transitions = [
            (Event.START, State.INITIAL_GRIPPER_OPEN),
            (Event.GRIPPER_SUCCEEDED, State.MOVE_TO_HOME),
            (Event.MOTION_SUCCEEDED, State.SEARCH_OBJECT),
            (Event.OBJECT_FOUND, State.MOVE_TO_OBJECT),
            (Event.MOTION_SUCCEEDED, State.GRIP_OBJECT),
            (Event.GRIPPER_SUCCEEDED, State.MOVE_TO_TARGET),
            (Event.MOTION_SUCCEEDED, State.RELEASE_OBJECT),
            (Event.GRIPPER_SUCCEEDED, State.RETURN_HOME),
            (Event.MOTION_SUCCEEDED, State.FINISHED),
            (Event.RESET, State.IDLE),
        ]

        for event, expected_state in transitions:
            logic.apply(event)
            self.assertIs(logic.state, expected_state)

    def test_stop_and_reset_cycle(self):
        logic = StateLogic()
        logic.apply(Event.START)
        logic.apply(Event.STOP)
        self.assertIs(logic.state, State.STOPPED)
        logic.apply(Event.RESET)
        self.assertIs(logic.state, State.IDLE)

    def test_failure_and_reset_cycle(self):
        logic = StateLogic()
        logic.fail()
        self.assertIs(logic.state, State.ERROR)
        logic.apply(Event.RESET)
        self.assertIs(logic.state, State.IDLE)

    def test_invalid_transition_is_rejected(self):
        logic = StateLogic()
        with self.assertRaises(ValueError):
            logic.apply(Event.OBJECT_FOUND)