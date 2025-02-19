import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
import time

class TFFilter(Node):
    def __init__(self):
        super().__init__('tf_filter_node')
        
        # Tạo subscriber cho topic /tf
        self.subscription = self.create_subscription(
            TFMessage,
            '/tf',
            self.tf_callback,
            100)
        
        # Tạo publisher cho topic đã lọc
        self.filtered_tf_publisher = self.create_publisher(TFMessage, '/export_tf', 100)

        # Tạo timer để phát dữ liệu với tần số đã lọc (0.1 giây)
        self.timer = self.create_timer(0.001, self.publish_filtered_tf)  # Chu kỳ 0.01 giây
        
        # Biến lưu dữ liệu TF mới nhất
        self.latest_tf_message = None

    def tf_callback(self, msg):
        # Lưu thông điệp TF mới nhất
        self.latest_tf_message = msg

    def publish_filtered_tf(self):
        if self.latest_tf_message:
            # Phát thông điệp TF mới nhất ra topic /export_tf
            self.filtered_tf_publisher.publish(self.latest_tf_message)
            self.get_logger().info('Published filtered TF data to /export_tf')

def main(args=None):
    rclpy.init(args=args)
    tf_filter = TFFilter()
    try:
        rclpy.spin(tf_filter)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()
