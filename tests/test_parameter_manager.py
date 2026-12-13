import unittest

from robotics_application.iodd.xml_parser import IODDParser
from robotics_application.gripper.parameter_manager import ParameterManager


class TestParameterManager(unittest.TestCase):

    def setUp(self):
        parser = IODDParser("config/TwoGrip-TG200-IODD1.1.xml")
        iodd = parser.parse()

        self.parameters = ParameterManager(
            parameters=iodd["parameters"],
            cycle_counter_source=lambda: 10,
        )

    def test_default_gripping_force(self):
        self.assertEqual(
            self.parameters.read_parameter(64),
            50,
        )

    def test_write_gripping_force(self):
        self.parameters.write_parameter(64, 75)

        self.assertEqual(
            self.parameters.read_parameter(64),
            75,
        )

    def test_cycle_counter_read(self):
        self.assertEqual(
            self.parameters.read_parameter(65),
            10,
        )

    def test_cycle_counter_write_rejected(self):
        with self.assertRaises(PermissionError):
            self.parameters.write_parameter(65, 20)

    def test_invalid_parameter_index(self):
        with self.assertRaises(KeyError):
            self.parameters.read_parameter(100)

    def test_value_out_of_range(self):
        with self.assertRaises(ValueError):
            self.parameters.write_parameter(64, 300)

    def test_invalid_value_type(self):
        with self.assertRaises(TypeError):
            self.parameters.write_parameter(64, "high")

    def test_factory_reset(self):
        self.parameters.write_parameter(64, 80)
        self.parameters.reset_factory_defaults()

        self.assertEqual(
            self.parameters.read_parameter(64),
            50,
        )


if __name__ == "__main__":
    unittest.main()