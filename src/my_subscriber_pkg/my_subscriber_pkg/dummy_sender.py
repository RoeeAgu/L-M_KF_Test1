import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import numpy as np
import random

class SmartDummySender(Node):
    def __init__(self):
        super().__init__('dummy_sender_node')
        
        # Publishers
        self.pub_noisy = self.create_publisher(Float64MultiArray, '/robot/noisy_state', 10)
        self.pub_wheels = self.create_publisher(Float64MultiArray, '/robot/wheels_status', 10)
        self.pub_ground = self.create_publisher(Float64MultiArray, '/robot/full_state', 10)

        self.timer = self.create_timer(0.05, self.timer_callback) # 20Hz
        self.get_logger().info('Smart Dummy Sender Started! Driving in a circle...')

        # --- מצב התחלתי של הרכב ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 1.0       # מהירות: 1 מטר לשנייה
        self.L = 2.5       # בסיס גלגלים
        self.delta = 0.15  # זווית היגוי קבועה (כדי לנסוע במעגל)
        self.dt = 0.05

    def timer_callback(self):
        # 1. קידום הרכב (פיזיקה פשוטה כדי לייצר "אמת")
        self.x += self.v * np.cos(self.theta) * self.dt
        self.y += self.v * np.sin(self.theta) * self.dt
        self.theta += (self.v * np.tan(self.delta) / self.L) * self.dt

        # 2. יצירת הודעת Ground Truth (האמת המדויקת)
        # [x, y, z, roll, pitch, yaw, vx, vy, vz, ax, ay, az]
        msg_ground = Float64MultiArray()
        msg_ground.data = [
            self.x, self.y, 0.0,           # Pos
            0.0, 0.0, self.theta,          # RPY
            self.v*np.cos(self.theta), self.v*np.sin(self.theta), 0.0, # Vel
            0.0, 0.0, 0.0                  # Acc
        ]
        self.pub_ground.publish(msg_ground)

        # 3. יצירת הודעות רועשות (Noise Simulation)
        # נוסיף רעש גאוסי הגיוני (לא סתם מספרים רנדומליים)
        gps_noise = 1.5 # סטיית תקן של מטר וחצי
        
        msg_noisy = Float64MultiArray()
        msg_noisy.data = [
            self.x + random.gauss(0, gps_noise),  # X רועש
            self.y + random.gauss(0, gps_noise),  # Y רועש
            0.0,
            0.0, 0.0, self.theta + random.gauss(0, 0.05), # Yaw רועש קצת
            0.0, 0.0, 0.0,
            0.0 + random.gauss(0, 0.2), 0.0, 0.0 # Acc X (מהירות קבועה = אפס תאוצה)
        ]
        self.pub_noisy.publish(msg_noisy)

        # 4. יצירת הודעת גלגלים (תואמת למהירות האמיתית)
        # V = (2*pi*r*RPM)/60  =>  RPM = (V*60)/(2*pi*r)
        r_wheel = 0.3
        target_rpm = (self.v * 60) / (2 * np.pi * r_wheel)
        
        msg_wheels = Float64MultiArray()
        # זווית ההיגוי (במעלות) + 4 גלגלים
        steering_deg = np.degrees(self.delta)
        msg_wheels.data = [steering_deg, target_rpm, target_rpm, target_rpm, target_rpm]
        self.pub_wheels.publish(msg_wheels)

def main(args=None):
    rclpy.init(args=args)
    node = SmartDummySender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()