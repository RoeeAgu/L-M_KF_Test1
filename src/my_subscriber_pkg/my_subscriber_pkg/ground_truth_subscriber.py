import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

class DataSubscriber(Node):
    def __init__(self):
        super().__init__('ground_subscriber_node')
        self.get_logger().info('Success! Subscriber Node Started.')

        # משתנים לאחסון המידע במחלקה (כדי שתוכל להשתמש בהם בהמשך)
        self.pos_x, self.pos_y, self.pos_z = 0.0, 0.0, 0.0
        self.roll, self.pitch, self.yaw    = 0.0, 0.0, 0.0
        self.vel_x, self.vel_y, self.vel_z = 0.0, 0.0, 0.0
        self.acc_x, self.acc_y, self.acc_z = 0.0, 0.0, 0.0

        # יצירת המנוי (Subscriber)
        self.create_subscription(
            Float64MultiArray,
            '/robot/full_state',   # שם הטופיק המדויק מהקוד שלהם
            self.state_callback,
            10)

    def state_callback(self, msg):
        # בדיקת בטיחות: האם הגיעו כל 12 המספרים?
        if len(msg.data) < 12:
            self.get_logger().warn('Received incomplete data array!')
            return

        # --- חילוץ הנתונים לפי האינדקסים ששלחת ---
        
        # 1. מיקום (Indices 0-2)
        self.pos_x = msg.data[0]
        self.pos_y = msg.data[1]
        self.pos_z = msg.data[2]

        # 2. זווית (Indices 3-5)
        self.roll  = msg.data[3]
        self.pitch = msg.data[4]
        self.yaw   = msg.data[5]

        # 3. מהירות (Indices 6-8)
        self.vel_x = msg.data[6]
        self.vel_y = msg.data[7]
        self.vel_z = msg.data[8]

        # 4. תאוצה (Indices 9-11)
        self.acc_x = msg.data[9]
        self.acc_y = msg.data[10]
        self.acc_z = msg.data[11]

        # הדפסה ללוג כדי לראות שהכל עובד
        self.get_logger().info(
            f'\nStatus Update- ground truth:\n'
            f'  Position: ({self.pos_x:.2f}, {self.pos_y:.2f}, {self.pos_z:.2f})\n'
            f'  Velocity: ({self.vel_x:.2f}, {self.vel_y:.2f}, {self.vel_z:.2f})'
        )

def main(args=None):
    rclpy.init(args=args)
    node = DataSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()