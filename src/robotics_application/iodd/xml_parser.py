import xml.etree.ElementTree as ET
from pathlib import Path


class IODDParser:
    """Dynamically parses an IO-Link IODD XML configuration."""

    def __init__(self, xml_path: str):
        self.xml_path = Path(xml_path)
        self.root = None
        self.text_map = {}

    def load_iodd(self):
        """Load and parse the IODD XML file."""

        if not self.xml_path.exists():
            raise FileNotFoundError(
                f"IODD file not found: {self.xml_path}"
            )

        tree = ET.parse(self.xml_path)
        self.root = tree.getroot()

        self._load_external_texts()

        return self.root

    @staticmethod
    def _tag(element):
        """Return an XML tag without its namespace."""

        return element.tag.split("}")[-1]

    def _find_all(self, parent, tag):
        """Find elements by local tag name, ignoring namespaces."""

        return [
            element
            for element in parent.iter()
            if self._tag(element) == tag
        ]

    def _load_external_texts(self):
        """Load human-readable text definitions."""

        for element in self._find_all(self.root, "Text"):
            text_id = element.get("id")
            value = element.get("value")

            if text_id and value:
                self.text_map[text_id] = value

    def _resolve_name(self, element):
        """Resolve an element's Name textId."""

        for child in element:
            if self._tag(child) == "Name":
                text_id = child.get("textId")
                return self.text_map.get(text_id, text_id)

        return None


    def _get_text_id(self, element):
        for child in element:
            if self._tag(child) == "Name":
                return child.get("textId")
        return None

    def get_device_info(self):
        """Extract device identification information."""

        devices = self._find_all(self.root, "DeviceIdentity")

        if not devices:
            raise ValueError("DeviceIdentity not found in IODD XML")

        device = devices[0]

        return {
            "vendor_id": device.get("vendorId"),
            "vendor_name": device.get("vendorName"),
            "device_id": device.get("deviceId"),
            "product_id": self._find_product_id(),
        }

    def _find_product_id(self):
        """Extract product ID from DeviceVariant."""

        variants = self._find_all(self.root, "DeviceVariant")

        if variants:
            return variants[0].get("productId")

        return None

    def get_parameters(self):
        """Extract custom variable definitions dynamically."""

        parameters = {}

        for variable in self._find_all(self.root, "Variable"):

            index = variable.get("index")

            # Ignore variables without an explicitly defined index.
            if index is None:
                continue

            datatype = next(
                (
                    child
                    for child in variable
                    if self._tag(child) == "Datatype"
                ),
                None,
            )

            if datatype is None:
                continue

            parameters[index] = {
                "id": variable.get("id"),
                "index": int(index),
                "name": self._resolve_name(variable),
                "access": variable.get("accessRights"),
                "default_value": (
                    int(variable.get("defaultValue"))
                    if variable.get("defaultValue") is not None
                    else None
                ),
                "data_type": datatype.get(
                    "{http://www.w3.org/2001/XMLSchema-instance}type"
                ),
                "bit_length": int(datatype.get("bitLength")),
            }

        return parameters

    def get_process_data(self):
        process_data = {}
        for direction in ("ProcessDataIn", "ProcessDataOut"):
            elements = self._find_all(self.root, direction)
            if not elements:
                continue
            definition = elements[0]
            fields = {}
            for item in self._find_all(definition, "RecordItem"):
                subindex = item.get("subindex")
                bit_offset = item.get("bitOffset")
                fields[self._get_text_id(item)] = {
                    "name": self._resolve_name(item),
                    "subindex": int(subindex),
                    "bit_offset": int(bit_offset),
                }
            process_data[direction] = {
                "id": definition.get("id"),
                "bit_length": int(definition.get("bitLength")),
                "fields": fields,
            }
        return process_data

    def get_events(self):
        """Extract device events."""

        events = []

        for event in self._find_all(self.root, "Event"):
            events.append({
                "type": event.get("type"),
                "code": int(event.get("code")),
                "name": self._resolve_name(event),
            })

        return events

    def parse(self):
        """Return the complete parsed device configuration."""

        if self.root is None:
            self.load_iodd()

        return {
            "device": self.get_device_info(),
            "parameters": self.get_parameters(),
            "process_data": self.get_process_data(),
            "events": self.get_events(),
        }