from src.robotics_application.iodd.xml_parser import IODDParser

parser = IODDParser(
    "config/TwoGrip-TG200-IODD1.1.xml"
)

result = parser.parse()

print("\nDEVICE INFORMATION")
print(result["device"])

print("\nPARAMETERS")
for index, parameter in result["parameters"].items():
    print(index, parameter)

print("\nPROCESS DATA")
for direction, definition in result["process_data"].items():
    print(direction, definition)

print("\nEVENTS")
print(result["events"])