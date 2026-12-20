import importlib.util
from pathlib import Path
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage

from vip3_perception.detection.latest_frame import LatestFrameBuffer


spec = importlib.util.spec_from_file_location(
    'gcn_node_latency_test', Path(__file__).resolve().parents[1] / 'scripts/gcn_slot_detector_node.py')
node = importlib.util.module_from_spec(spec)
spec.loader.exec_module(node)


class TestGcnLatency(unittest.TestCase):
    def test_latest_pending_frame_replaces_backlog_and_preserves_receipt_time(self):
        frames = LatestFrameBuffer()
        with patch('vip3_perception.detection.latest_frame.time.monotonic', side_effect=[10., 11., 12.]):
            frames.put('old')
            self.assertEqual(frames.take(), ('old', 10.))
            frames.put('intermediate')
            frames.put('latest')
        self.assertEqual(frames.take(), ('latest', 12.))
        self.assertIsNone(frames.take(timeout=0))
        frames.close()
        frames.put('after shutdown')
        self.assertIsNone(frames.take(timeout=0))

    def detector(self):
        detector = node.GcnSlotDetector.__new__(node.GcnSlotDetector)
        detector.input_size, detector.extent_m, detector.max_age = 512, 10., .5
        detector.model = detector.torch = detector.device = None
        detector.stopping = threading.Event()
        detector.slots_pub, detector.overlay_pub = Mock(), Mock()
        return detector

    def process(self, detector, msg, times):
        parameters = {'/perception/svm': {'center_x_m': 1.5275}}
        with patch.object(node.time, 'monotonic', side_effect=times), \
                patch.object(node.rospy.Time, 'now', side_effect=AssertionError('wall time used')), \
                patch.object(node.rospy, 'get_param', side_effect=lambda k, d=None: parameters.get(k, d)), \
                patch.object(node.rospy, 'logwarn_throttle'), \
                patch.object(node.rospy, 'logerr_throttle') as errors, \
                patch.object(node.cv2, 'imdecode', return_value=np.zeros((512, 512, 3), np.uint8)), \
                patch.object(node, 'infer', return_value=(np.zeros((512, 512, 3), np.uint8), [])) as infer:
            detector.process(msg, 10.)
            errors.assert_not_called()
            return infer.call_count

    def test_source_clock_offsets_do_not_drop_fresh_frames(self):
        for source_stamp in (0., 1., 2000000000.):
            detector = self.detector()
            msg = CompressedImage()
            msg.header.stamp = rospy.Time.from_sec(source_stamp)
            self.assertEqual(self.process(detector, msg, [10.01, 10.05, 10.06, 10.07, 10.08]), 1)
            detector.slots_pub.publish.assert_called_once()
            detector.overlay_pub.publish.assert_called_once()
            self.assertEqual(detector.overlay_pub.publish.call_args[0][0].header, msg.header)

    def test_expired_queue_input_and_slow_inference_do_not_publish(self):
        for times, expected_inferences in (([10.6], 0), ([10.01, 10.6], 1),
                                           ([10.01, 10.05, 10.06, 10.07, 10.6], 1)):
            detector = self.detector()
            self.assertEqual(self.process(detector, CompressedImage(), times), expected_inferences)
            detector.slots_pub.publish.assert_not_called()
            detector.overlay_pub.publish.assert_not_called()


if __name__ == '__main__':
    unittest.main()
