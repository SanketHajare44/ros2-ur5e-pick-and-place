from enum import Enum


class WorkflowState(Enum):
    IDLE = "IDLE"
    VALIDATE = "VALIDATE"
    HOME = "HOME"
    PRE_GRASP = "PRE_GRASP"
    GRASP = "GRASP"
    CLOSE = "CLOSE"
    VERIFY_GRIP = "VERIFY_GRIP"
    RETRY_OPEN = "RETRY_OPEN"
    LIFT = "LIFT"
    PLACE = "PLACE"
    OPEN = "OPEN"
    RETREAT = "RETREAT"
    COMPLETED = "COMPLETED"
    FAILED = "FAILED"


class PickPlaceWorkflow:

    def __init__(self, max_grasp_attempts=2):
        self.state = WorkflowState.IDLE
        self.max_grasp_attempts = max_grasp_attempts
        self.grasp_attempts = 0
        self.object_id = None

    def _transition(self, new_state):
        self.state = new_state
        print(f"[WORKFLOW] State: {self.state.value}")

    def start(self, object_id):
        if self.state not in (
            WorkflowState.IDLE,
            WorkflowState.COMPLETED,
            WorkflowState.FAILED,
        ):
            raise RuntimeError("Workflow is already active.")

        self.object_id = object_id
        self.grasp_attempts = 0
        self._transition(WorkflowState.VALIDATE)

    def validation_passed(self):
        self._require_state(WorkflowState.VALIDATE)
        self._transition(WorkflowState.HOME)

    def home_reached(self):
        self._require_state(WorkflowState.HOME)
        self._transition(WorkflowState.PRE_GRASP)

    def pre_grasp_reached(self):
        self._require_state(WorkflowState.PRE_GRASP)
        self._transition(WorkflowState.GRASP)

    def grasp_reached(self):
        self._require_state(WorkflowState.GRASP)
        self.grasp_attempts += 1
        self._transition(WorkflowState.CLOSE)

    def close_command_sent(self):
        self._require_state(WorkflowState.CLOSE)
        self._transition(WorkflowState.VERIFY_GRIP)

    def verify_grip(self, part_gripped):
        self._require_state(WorkflowState.VERIFY_GRIP)

        if part_gripped:
            self._transition(WorkflowState.LIFT)
            return "grasp_success"

        if self.grasp_attempts < self.max_grasp_attempts:
            self._transition(WorkflowState.RETRY_OPEN)
            return "retry"

        self._transition(WorkflowState.FAILED)
        return "grasp_failed"

    def retry_open_completed(self):
        self._require_state(WorkflowState.RETRY_OPEN)
        self._transition(WorkflowState.GRASP)

    def lift_completed(self):
        self._require_state(WorkflowState.LIFT)
        self._transition(WorkflowState.PLACE)

    def place_reached(self):
        self._require_state(WorkflowState.PLACE)
        self._transition(WorkflowState.OPEN)

    def open_command_sent(self):
        self._require_state(WorkflowState.OPEN)
        self._transition(WorkflowState.RETREAT)

    def retreat_completed(self):
        self._require_state(WorkflowState.RETREAT)
        self._transition(WorkflowState.COMPLETED)

    def _require_state(self, expected_state):
        if self.state != expected_state:
            raise RuntimeError(
                f"Expected {expected_state.value}, "
                f"but current state is {self.state.value}."
            )