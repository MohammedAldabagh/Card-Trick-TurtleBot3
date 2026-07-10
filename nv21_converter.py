"""
nv21_converter.py
~~~~~~~~~~~~~~~~~
Converts the Raspberry Pi camera raw NV21 image (/camera/image_raw)
to a standard BGR image (/camera/image_bgr) that OpenCV can use.
This must be running before mission_runner.
"""

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class Nv21Converter(Node):

    def __init__(self):
        super().__init__('nv21_converter')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, '/camera/image_bgr', 10)
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self._cb, 10)
        self.get_logger().info('NV21 converter ready')

    def _cb(self, msg: Image):
        try:
            nv21 = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height * 3 // 2, msg.width)
            bgr = cv2.cvtColor(nv21, cv2.COLOR_YUV2BGR_NV21)
            out = self.bridge.cv2_to_imgmsg(bgr, 'bgr8')
            out.header = msg.header
            self.pub.publish(out)
        except Exception as e:
            self.get_logger().error(f'Conversion failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = Nv21Converter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
