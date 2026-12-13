import unittest

from robotics_application.vision.vision_simulator import VisionSimulator


class TestVisionSimulator(unittest.TestCase):

    def setUp(self):
        self.vision = VisionSimulator()

    def test_generate_detections(self):
        detections = self.vision.generate_detections()
        self.assertEqual(len(detections), 3)

    def test_detection_frame(self):
        detections = self.vision.generate_detections()
        self.assertEqual(detections[0]["frame_id"], "camera_frame")

    def test_valid_detection_filter(self):
        detections = self.vision.get_valid_detections()
        self.assertEqual(len(detections), 1)
        self.assertEqual(detections[0]["object_id"], "object_1")

    def test_confidence_filter(self):
        detections = self.vision.get_valid_detections()
        for detection in detections:
            self.assertGreaterEqual(detection["confidence"], 0.8)


if __name__ == "__main__":
    unittest.main()