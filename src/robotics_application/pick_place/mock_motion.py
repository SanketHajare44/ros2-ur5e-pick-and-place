from robotics_application.pick_place.motion_interface import MotionInterface


class MockMotionInterface(MotionInterface):

    def __init__(self):
        self.motion_history = []

    def _execute_motion(self, action):
        print(f"[MOCK ROBOT] Executing: {action}")

        self.motion_history.append(action)

        print(f"[MOCK ROBOT] Completed: {action}")

        return True

    def move_home(self):
        return self._execute_motion("Move to Home position")

    def move_to_pre_grasp(self, pose):
        return self._execute_motion(
            f"Move to pre-grasp position for {pose}"
        )

    def move_to_grasp(self, pose):
        return self._execute_motion(
            f"Move to grasp position for {pose}"
        )

    def lift_object(self):
        return self._execute_motion("Lift object")

    def move_to_place(self):
        return self._execute_motion("Move to place position")

    def retreat(self):
        return self._execute_motion("Retreat to safe position")