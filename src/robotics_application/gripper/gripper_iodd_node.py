import logging
import time

from robotics_application.iodd.xml_parser import IODDParser
from robotics_application.gripper.gripper_simulator import GripperSimulator
from robotics_application.gripper.parameter_manager import ParameterManager
from robotics_application.mqtt.mqtt_client import GripperMQTTClient


class GripperIODDNode:
    """Coordinates the gripper simulation and MQTT communication."""

    def __init__(self, xml_path, broker_host="localhost"):
        # Parse device configuration dynamically.
        parser = IODDParser(xml_path)
        self.iodd = parser.parse()

        process_data = self.iodd["process_data"]
        parameters = self.iodd["parameters"]

        # Initialize gripper components.
        self.gripper = GripperSimulator(process_data)

        self.parameter_manager = ParameterManager(
            parameters=parameters,
            cycle_counter_source=lambda: self.gripper.cycle_counter,
        )

        # Initialize MQTT communication.
        self.mqtt = GripperMQTTClient(host=broker_host)
        self.mqtt.set_command_callback(self.handle_message)

    def handle_message(self, topic, payload):
        """Process incoming MQTT messages."""

        try:
            if topic == "gripper/commands":
                self.handle_gripper_command(payload)

            elif topic == "gripper/parameters/read":
                self.handle_parameter_read(payload)

            elif topic == "gripper/parameters/write":
                self.handle_parameter_write(payload)

        except (ValueError, TypeError, KeyError, PermissionError, RuntimeError) as error:
            logging.warning("Request rejected: %s", error)

            self.mqtt.publish(
                "gripper/error",
                {"error": str(error)},
            )

    def handle_gripper_command(self, payload):
        close = payload.get("close", False)
        open_ = payload.get("open", False)

        if not isinstance(close, bool) or not isinstance(open_, bool):
            raise TypeError("Open and close commands must be boolean.")

        object_present = payload.get("object_present", False)

        if not isinstance(object_present, bool):
            raise TypeError("object_present must be boolean.")

        self.gripper.command(
            close=close,
            open_=open_,
            object_present=object_present,
        )

    def handle_parameter_read(self, payload):
        index = payload.get("index")

        value = self.parameter_manager.read_parameter(index)

        self.mqtt.publish(
            "gripper/parameters/response",
            {
                "index": index,
                "value": value,
                "operation": "read",
                "success": True,
            },
        )

    def handle_parameter_write(self, payload):
        index = payload.get("index")
        value = payload.get("value")

        self.parameter_manager.write_parameter(index, value)

        self.mqtt.publish(
            "gripper/parameters/response",
            {
                "index": index,
                "value": value,
                "operation": "write",
                "success": True,
            },
        )

    def publish_status(self):
        status = self.gripper.get_status()

        self.mqtt.publish(
            "gripper/status",
            status,
        )

        process_data = self.gripper.encode_process_data()

        self.mqtt.publish(
            "gripper/process_data",
            {
                "process_data_in": process_data,
            },
        )

    def run(self, publish_interval=0.1):
        logging.info("Starting Gripper IODD Node.")

        self.mqtt.connect()

        try:
            while True:
                self.gripper.update()
                self.publish_status()
                time.sleep(publish_interval)

        except KeyboardInterrupt:
            logging.info("Stopping Gripper IODD Node.")

        finally:
            self.mqtt.disconnect()


if __name__ == "__main__":
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
    )

    node = GripperIODDNode(
        xml_path="config/TwoGrip-TG200-IODD1.1.xml",
    )

    node.run()