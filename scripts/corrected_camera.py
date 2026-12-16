#!/usr/bin/env python3
"""Apply the experimental 640x640 landmark calibration before ground projection."""

from collections import deque
from math import isfinite
from threading import Lock

import cv2
import rclpy
from cv_bridge import CvBridgeError
from humanoid_interfaces.msg import ImuMsg
from rclpy.logging import get_logger
from rclpy.qos import qos_profile_sensor_data
from robot_vision.camera_node import CameraNode
from robot_vision.vision_pipeline import VisionPipeline


# Fitted on 609 walking frames. Columns: dp*u, dr*v, dp*v, dr*u, bias.
COEFFICIENTS = (
    (0.0859256737, 0.0943617673, -0.139034030, -0.0559980850, -24.4481533),
    (0.00274709570, -0.0198247155, -0.00625829617, 0.0115269021, -5.61456484),
)
MAX_GAP_NS = 20_000_000


def correct_point(point, dp, dr):
    u, v = point
    features = (dp * u, dr * v, dp * v, dr * u, 1.0)
    du, dv = (sum(a * b for a, b in zip(row, features)) for row in COEFFICIENTS)
    return u + du, v + dv


class CorrectedPipeline(VisionPipeline):
    def __init__(self, detector, hsv, pitch_zero, roll_zero):
        super().__init__(detector, hsv)
        if (detector.w, detector.h) != (640, 640):
            raise ValueError("Pitch/roll calibration requires a 640x640 detector")
        self.logger = get_logger("landmark_correction")
        self.pitch_zero = pitch_zero
        self.roll_zero = roll_zero
        self.samples = deque(maxlen=200)
        self.lock = Lock()

    def add_imu(self, stamp, pitch, roll):
        if not (isfinite(pitch) and isfinite(roll)):
            return
        with self.lock:
            if self.samples and stamp < self.samples[-1][0]:
                self.samples.clear()
            self.samples.append((stamp, pitch, roll))

    def process(self, frame):
        image, stamp = frame
        result = super().process(image)
        if not result.intersections or stamp <= 0:
            return result

        # Match after inference so samples arriving during inference are available.
        with self.lock:
            sample = min(self.samples, key=lambda s: abs(s[0] - stamp), default=None)
        if sample is None or abs(sample[0] - stamp) > MAX_GAP_NS:
            self.logger.warning(
                "No /bridge sample within 20 ms, using original landmark pixels",
                throttle_duration_sec=5.0,
            )
            return result

        dp = sample[1] - self.pitch_zero
        dr = sample[2] - self.roll_zero
        left, top = result.letterbox_pad
        height, width = image.shape[:2]
        right = left + int(width * result.letterbox_scale)
        bottom = top + int(height * result.letterbox_scale)
        for item in result.intersections:
            u, v = correct_point(item["point"], dp, dr)
            if left <= u < right and top <= v < bottom:
                item["point"] = (u, v)
        return result


class CorrectedCamera(CameraNode):
    def __init__(self):
        super().__init__()
        self.pipeline = CorrectedPipeline(
            self.pipeline.detector, self.pipeline.hsv,
            self.declare_parameter("pitch_zero_deg", 0.0).value,
            self.declare_parameter("roll_zero_deg", 0.0).value,
        )
        self.create_subscription(ImuMsg, "/bridge", self.on_imu, qos_profile_sensor_data)
        self.get_logger().info("Experimental L/T/X pixel correction enabled (/bridge)")

    def on_imu(self, msg):
        self.pipeline.add_imu(self.get_clock().now().nanoseconds, msg.pitch, msg.roll)

    def image_callback(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().error(str(error))
            self.publish_status(2)
            return

        # The parent worker grabs only the latest frame. Keep its timestamp attached.
        stamp = msg.header.stamp
        with self.frame_lock:
            self.latest_frame = (image, stamp.sec * 10**9 + stamp.nanosec)
        self.frame_event.set()


def main():
    rclpy.init()
    node = CorrectedCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_event.set()
        node.frame_event.set()
        node.worker_thread.join()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
