class VisionSimulator:
    def __init__(self, min_confidence=0.8):
        self.min_confidence = min_confidence

        # Simulated object detections in the camera frame
        self.detections = [
            {
                "object_id": "object_1",
                "frame_id": "camera_frame",
                "position": {"x": 0.40, "y": 0.15, "z": 0.10},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                "confidence": 0.95,
                "valid": True,
            },
            {
                "object_id": "object_2",
                "frame_id": "camera_frame",
                "position": {"x": 0.30, "y": -0.20, "z": 0.08},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                "confidence": 0.65,
                "valid": True,
            },
            {
                "object_id": "object_3",
                "frame_id": "camera_frame",
                "position": {"x": 0.50, "y": 0.10, "z": 0.12},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                "confidence": 0.98,
                "valid": False,
            },
        ]

    def generate_detections(self):
        """Return all simulated object detections."""
        return self.detections

    def get_valid_detections(self):
        """Filter detections using validity and confidence."""
        return [
            detection
            for detection in self.detections
            if detection["valid"]
            and detection["confidence"] >= self.min_confidence
        ]
