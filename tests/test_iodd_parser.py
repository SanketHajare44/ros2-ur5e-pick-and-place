import time
import unittest

from robotics_application.iodd.xml_parser import IODDParser
from robotics_application.gripper.gripper_simulator import GripperSimulator


class TestGripperSimulator(unittest.TestCase):

    def setUp(self):
        parser = IODDParser("config/TwoGrip-TG200-IODD1.1.xml")
        iodd = parser.parse()

        self.gripper = GripperSimulator(
            process_data=iodd["process_data"],
            settling_time=0.1,
        )

    def test_initial_state(self):
        status = self.gripper.get_status()

        self.assertTrue(status["gripper_open"])
        self.assertFalse(status["gripper_closed"])
        self.assertFalse(status["part_gripped"])

    def test_successful_grasp(self):
        self.gripper.command(close=True, object_present=True)

        time.sleep(0.15)
        status = self.gripper.get_status()

        self.assertTrue(status["gripper_closed"])
        self.assertTrue(status["part_gripped"])

    def test_missed_grasp(self):
        self.gripper.command(close=True, object_present=False)

        time.sleep(0.15)
        status = self.gripper.get_status()

        self.assertTrue(status["gripper_closed"])
        self.assertFalse(status["part_gripped"])

    def test_conflicting_commands(self):
        with self.assertRaises(ValueError):
            self.gripper.command(close=True, open_=True)

    def test_process_data_encoding(self):
        encoded = self.gripper.encode_process_data()

        self.assertEqual(encoded, 0b00000010)


if __name__ == "__main__":
    unittest.main()