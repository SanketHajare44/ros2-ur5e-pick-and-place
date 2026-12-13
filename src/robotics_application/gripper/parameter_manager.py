class ParameterManager:
    """Manages IO-Link parameters using dynamically parsed IODD metadata."""

    def __init__(self, parameters, cycle_counter_source=None):
        self.parameters = parameters
        self.cycle_counter_source = cycle_counter_source

        self.values = {}

        # Initialize parameters using their XML default values.
        for index, metadata in self.parameters.items():
            if metadata["default_value"] is not None:
                self.values[int(index)] = metadata["default_value"]

            elif metadata["access"] == "ro":
                self.values[int(index)] = 0

    def _get_parameter(self, index):
        """Retrieve parameter metadata by index."""

        parameter = self.parameters.get(str(index))

        if parameter is None:
            raise KeyError(f"Unknown parameter index: {index}")

        return parameter

    def read_parameter(self, index):
        """Read a parameter value."""

        parameter = self._get_parameter(index)
        index = int(index)

        if parameter["id"] == "V_CycleCounter":
            if self.cycle_counter_source is not None:
                return self.cycle_counter_source()

        return self.values[index]

    def write_parameter(self, index, value):
        """Write a parameter after checking access rights and data limits."""

        parameter = self._get_parameter(index)
        index = int(index)

        if parameter["access"] != "rw":
            raise PermissionError(
                f"Parameter {parameter['name']} is read-only."
            )

        if not isinstance(value, int) or isinstance(value, bool):
            raise TypeError("Parameter value must be an integer.")

        bit_length = parameter["bit_length"]
        maximum_value = (1 << bit_length) - 1

        if not 0 <= value <= maximum_value:
            raise ValueError(
                f"Value must be between 0 and {maximum_value}."
            )

        self.values[index] = value
        return True

    def reset_factory_defaults(self):
        """Restore parameters to their XML-defined default values."""

        for index, parameter in self.parameters.items():
            if parameter["default_value"] is not None:
                self.values[int(index)] = parameter["default_value"]