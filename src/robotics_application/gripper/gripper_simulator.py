import time


class GripperSimulator:
    """Simulates the TwoGrip TG-200 gripper."""

    def __init__(self, process_data, settling_time=1.0):
        self.process_data = process_data
        self.settling_time = settling_time

        # Initial gripper state
        self.is_open = True
        self.is_closed = False
        self.part_gripped = False

        # Motion state
        self.is_moving = False
        self.target_state = None
        self.motion_started_at = None
        self.object_present = False

        # Gripper statistics
        self.cycle_counter = 0

    def command(self, close=False, open_=False, object_present=False):
        """Start an open or close operation."""

        if close and open_:
            raise ValueError(
                "Conflicting commands: Open and Close cannot both be active."
            )

        if not close and not open_:
            return False

        if self.is_moving:
            raise RuntimeError("Gripper is already moving.")

        self.target_state = "closed" if close else "open"
        self.object_present = object_present if close else False

        self.motion_started_at = time.monotonic()
        self.is_moving = True

        return True

    def update(self):
        """Complete movement after the actuator settling delay."""

        if not self.is_moving:
            return

        elapsed = time.monotonic() - self.motion_started_at

        if elapsed < self.settling_time:
            return

        if self.target_state == "closed":
            self.is_open = False
            self.is_closed = True
            self.part_gripped = self.object_present
            self.cycle_counter += 1

        elif self.target_state == "open":
            self.is_open = True
            self.is_closed = False
            self.part_gripped = False

        self.is_moving = False
        self.target_state = None
        self.motion_started_at = None

    def get_status(self):
        """Return current gripper status."""

        self.update()

        return {
            "part_gripped": self.part_gripped,
            "gripper_open": self.is_open,
            "gripper_closed": self.is_closed,
            "is_moving": self.is_moving,
            "cycle_counter": self.cycle_counter,
        }

    def encode_process_data(self):
        """Encode status into the IO-Link ProcessDataIn byte."""

        status = self.get_status()
        fields = self.process_data["ProcessDataIn"]["fields"]

        values = {
            "TI_PartGripped": status["part_gripped"],
            "TI_GripperOpen": status["gripper_open"],
            "TI_GripperClosed": status["gripper_closed"],
        }

        data = 0

        for text_id, value in values.items():
            if text_id not in fields:
                raise KeyError(f"Missing IODD field: {text_id}")

            if value:
                bit_offset = fields[text_id]["bit_offset"]
                data |= 1 << bit_offset

        return data

    def decode_process_data(self, command_byte):
        """Decode IO-Link ProcessDataOut commands."""

        fields = self.process_data["ProcessDataOut"]["fields"]

        close_offset = fields["TI_CmdClose"]["bit_offset"]
        open_offset = fields["TI_CmdOpen"]["bit_offset"]

        close = bool(command_byte & (1 << close_offset))
        open_ = bool(command_byte & (1 << open_offset))

        return {
            "close": close,
            "open": open_,
        }