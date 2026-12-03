from enum import Enum, auto


class State(Enum):
    IDLE = auto()
    INITIAL_GRIPPER_OPEN = auto()
    MOVE_TO_HOME = auto()
    SEARCH_OBJECT = auto()
    MOVE_TO_OBJECT = auto()
    GRIP_OBJECT = auto()
    MOVE_TO_TARGET = auto()
    RELEASE_OBJECT = auto()
    RETURN_HOME = auto()
    FINISHED = auto()
    STOPPED = auto()
    ERROR = auto()


class Event(Enum):
    START = auto()
    OBJECT_FOUND = auto()
    MOTION_SUCCEEDED = auto()
    GRIPPER_SUCCEEDED = auto()
    STOP = auto()
    RESET = auto()


class StateLogic:
    TRANSITIONS = {
        (State.IDLE, Event.START): State.INITIAL_GRIPPER_OPEN,
        (State.INITIAL_GRIPPER_OPEN, Event.GRIPPER_SUCCEEDED): State.MOVE_TO_HOME,
        (State.MOVE_TO_HOME, Event.MOTION_SUCCEEDED): State.SEARCH_OBJECT,
        (State.SEARCH_OBJECT, Event.OBJECT_FOUND): State.MOVE_TO_OBJECT,
        (State.MOVE_TO_OBJECT, Event.MOTION_SUCCEEDED): State.GRIP_OBJECT,
        (State.GRIP_OBJECT, Event.GRIPPER_SUCCEEDED): State.MOVE_TO_TARGET,
        (State.MOVE_TO_TARGET, Event.MOTION_SUCCEEDED): State.RELEASE_OBJECT,
        (State.RELEASE_OBJECT, Event.GRIPPER_SUCCEEDED): State.RETURN_HOME,
        (State.RETURN_HOME, Event.MOTION_SUCCEEDED): State.FINISHED,
        (State.FINISHED, Event.RESET): State.IDLE,
        (State.STOPPED, Event.RESET): State.IDLE,
        (State.ERROR, Event.RESET): State.IDLE,
    }
    ACTIVE_STATES = {
        State.SEARCH_OBJECT,
        State.INITIAL_GRIPPER_OPEN,
        State.MOVE_TO_HOME,
        State.MOVE_TO_OBJECT,
        State.GRIP_OBJECT,
        State.MOVE_TO_TARGET,
        State.RELEASE_OBJECT,
        State.RETURN_HOME,
    }

    def __init__(self):
        self.state = State.IDLE

    def apply(self, event: Event):
        if event == Event.STOP and self.state in self.ACTIVE_STATES:
            self.state = State.STOPPED
            return
        next_state = self.TRANSITIONS.get((self.state, event))
        if next_state is None:
            raise ValueError(f'Ereignis {event.name} ist in {self.state.name} nicht erlaubt.')
        self.state = next_state

    def fail(self):
        self.state = State.ERROR