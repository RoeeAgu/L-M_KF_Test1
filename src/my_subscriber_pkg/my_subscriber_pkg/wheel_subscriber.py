import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

class WheelsSubscriber(Node):
    def __init__(self):
        super().__init__('wheels_subscriber_node')
        self.get_logger().info('Wheels Subscriber Started...')

        # משתנים לאחסון
        self.steering_angle = 0.0
        self.wheel_rpms = []

        # האזנה לטופיק השלישי בלבד
        self.create_subscription(
            Float64MultiArray,
            '/robot/wheels_status',
            self.wheels_callback,
            10)

    def wheels_callback(self, msg):
        # הגנה: חייב להיות לפחות ערך אחד לזווית ועוד אחד לגלגל
        if len(msg.data) < 2:
            return

        # פירוק הנתונים לפי ההגדרה:
        # האיבר הראשון (0) הוא זווית ההיגוי
        self.steering_angle = msg.data[0]
        
        # כל שאר האיברים (מ-1 והלאה) הם ה-RPM של הגלגלים
        self.wheel_rpms = msg.data[1:]

        # הדפסה ללוג
        self.get_logger().info(
            f'Wheels Status -> Angle: {self.steering_angle:.2f} | RPMs: {list(self.wheel_rpms)}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = WheelsSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()