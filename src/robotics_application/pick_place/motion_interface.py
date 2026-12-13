from abc import ABC, abstractmethod


class MotionInterface(ABC):

    @abstractmethod
    def move_home(self):
        pass

    @abstractmethod
    def move_to_pre_grasp(self, pose):
        pass

    @abstractmethod
    def move_to_grasp(self, pose):
        pass

    @abstractmethod
    def lift_object(self):
        pass

    @abstractmethod
    def move_to_place(self):
        pass

    @abstractmethod
    def retreat(self):
        pass