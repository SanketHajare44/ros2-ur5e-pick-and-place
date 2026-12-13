import json
import logging

import paho.mqtt.client as mqtt


class GripperMQTTClient:
    """MQTT communication layer for the TwoGrip gripper."""

    def __init__(
        self,
        host="localhost",
        port=1883,
        client_id="gripper_iodd_node",
    ):
        self.host = host
        self.port = port

        self.client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
        )

        self.command_callback = None
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code == 0:
            logging.info("Connected to MQTT broker.")

            client.subscribe("gripper/commands")
            client.subscribe("gripper/parameters/read")
            client.subscribe("gripper/parameters/write")

        else:
            logging.error("MQTT connection failed: %s", reason_code)

    def _on_message(self, client, userdata, message):
        try:
            payload = json.loads(message.payload.decode())

            if self.command_callback:
                self.command_callback(message.topic, payload)

        except (json.JSONDecodeError, UnicodeDecodeError):
            logging.exception("Invalid MQTT message received.")

    def set_command_callback(self, callback):
        self.command_callback = callback

    def connect(self):
        self.client.connect(self.host, self.port, keepalive=60)
        self.client.loop_start()

    def publish(self, topic, payload):
        message = json.dumps(payload)

        result = self.client.publish(
            topic,
            message,
            qos=1,
        )

        if result.rc != mqtt.MQTT_ERR_SUCCESS:
            logging.error("Failed to publish to %s", topic)

        return result.rc == mqtt.MQTT_ERR_SUCCESS

    def disconnect(self):
        self.client.loop_stop()
        self.client.disconnect()
        logging.info("Disconnected from MQTT broker.")