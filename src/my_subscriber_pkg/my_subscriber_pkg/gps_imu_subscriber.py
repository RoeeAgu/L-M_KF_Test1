import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

class GpsImuSubscriber(Node):
    def __init__(self):
        super().__init__('gps_imu_subscriber_node')
        self.get_logger().info('GPS/IMU (Noisy) Subscriber Started...')

        # --- משתנים לאחסון הנתונים הרועשים ---
        # GPS Data
        self.noisy_pos_x = 0.0
        self.noisy_pos_y = 0.0
        self.noisy_pos_z = 0.0
        
        # IMU Orientation (RPY)
        self.noisy_roll  = 0.0
        self.noisy_pitch = 0.0
        self.noisy_yaw   = 0.0
        
        # GPS Velocity
        self.noisy_vel_x = 0.0
        self.noisy_vel_y = 0.0
        self.noisy_vel_z = 0.0
        
        # IMU Acceleration
        self.noisy_acc_x = 0.0
        self.noisy_acc_y = 0.0
        self.noisy_acc_z = 0.0

        # --- יצירת המנוי (Subscriber) ---
        # אנחנו מאזינים לטופיק שצוות הסימולטור (או הסימולטור שבנינו) משדר
        self.create_subscription(
            Float64MultiArray,
            '/robot/noisy_state', 
            self.listener_callback,
            10)

    def listener_callback(self, msg):
        # בדיקת בטיחות: חייבים להגיע 12 ערכים
        if len(msg.data) < 12:
            self.get_logger().warn('Incomplete Noisy Data Received!')
            return

        # --- פירוק המידע למשתנים (Unpacking) ---
        
        # 1. מיקום רועש (0-2)
        self.noisy_pos_x = msg.data[0]
        self.noisy_pos_y = msg.data[1]
        self.noisy_pos_z = msg.data[2]

        # 2. זווית רועשת (3-5)
        self.noisy_roll  = msg.data[3]
        self.noisy_pitch = msg.data[4]
        self.noisy_yaw   = msg.data[5]

        # 3. מהירות רועשת (6-8)
        self.noisy_vel_x = msg.data[6]
        self.noisy_vel_y = msg.data[7]
        self.noisy_vel_z = msg.data[8]

        # 4. תאוצה רועשת (9-11)
        self.noisy_acc_x = msg.data[9]
        self.noisy_acc_y = msg.data[10]
        self.noisy_acc_z = msg.data[11]

        # הדפסה ללוג לבדיקה
        self.get_logger().info(
            f'Noisy GPS: ({self.noisy_pos_x:.2f}, {self.noisy_pos_y:.2f}) | '
            f'Noisy Accel Z: {self.noisy_acc_z:.2f}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = GpsImuSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()