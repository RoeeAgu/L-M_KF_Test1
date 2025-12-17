import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import numpy as np
import math

class EKFNode(Node):
    def __init__(self):
        super().__init__('ekf_node')
        self.get_logger().info('EKF Node Started. Calculating RMSE against Ground Truth...')

        # --- פרמטרים של הרכב ---
        self.L = 2.5
        self.wheel_radius = 0.3
        self.dt = 0.02

        # --- וקטור המצב (State Vector) ---
        # x = [pos_x, pos_y, theta, v]
        self.x = np.zeros(4)
        self.P = np.eye(4) * 1.0

        # --- מטריצות רעש ---
        self.Q = np.diag([0.1, 0.1, 0.01, 0.1]) 
        self.R_gps = np.diag([2.0, 2.0])
        self.R_yaw = np.array([[0.1]])
        self.R_vel = np.array([[0.5]])

        # --- משתנים לחישוב שגיאה (RMSE) ---
        self.ground_truth = None # נשמור פה את האמת האחרונה שהגיעה
        self.rmse_sum_sq = np.zeros(4) # צבירת סכום ריבועי השגיאה לכל משתנה
        self.rmse_count = 0            # מספר הדגימות

        # --- משתנים לשמירת הקלטים האחרונים ---
        self.last_steering = 0.0
        self.last_acc_x = 0.0
        
        # --- Publishers & Subscribers ---
        self.pub_estimated = self.create_publisher(Float64MultiArray, '/robot/estimated_state', 10)

        self.sub_wheels = self.create_subscription(
            Float64MultiArray, '/robot/wheels_status', self.wheels_callback, 10)

        self.sub_noisy = self.create_subscription(
            Float64MultiArray, '/robot/noisy_state', self.noisy_callback, 10)
            
        # --- הוספנו: האזנה ל-Ground Truth לצורך בדיקה ---
        self.sub_gt = self.create_subscription(
            Float64MultiArray, '/robot/full_state', self.gt_callback, 10)

        self.timer = self.create_timer(self.dt, self.ekf_loop)

    def gt_callback(self, msg):
        # המרה של הודעת ה-Ground Truth לפורמט של המצב שלנו [x, y, theta, v]
        if len(msg.data) >= 9:
            gt_x = msg.data[0]
            gt_y = msg.data[1]
            gt_theta = msg.data[5] # Yaw
            # חישוב גודל מהירות מתוך רכיבי המהירות
            vx, vy = msg.data[6], msg.data[7]
            gt_v = math.sqrt(vx**2 + vy**2)
            
            self.ground_truth = np.array([gt_x, gt_y, gt_theta, gt_v])

    def wheels_callback(self, msg):
        if len(msg.data) >= 2:
            self.last_steering = np.radians(msg.data[0]) 
            rpms = msg.data[1:]
            avg_rpm = sum(rpms) / len(rpms)
            self.measured_v_from_wheels = (2 * np.pi * self.wheel_radius * avg_rpm) / 60.0

    def noisy_callback(self, msg):
        if len(msg.data) >= 12:
            self.z_gps = np.array([msg.data[0], msg.data[1]])
            self.z_yaw = msg.data[5]
            self.last_acc_x = msg.data[9]

    def ekf_loop(self):
        # 1. PREDICTION
        px, py, theta, v = self.x
        delta = self.last_steering
        a = self.last_acc_x

        px_new = px + v * np.cos(theta) * self.dt
        py_new = py + v * np.sin(theta) * self.dt
        theta_new = theta + (v * np.tan(delta) / self.L) * self.dt
        v_new = v + a * self.dt

        self.x = np.array([px_new, py_new, theta_new, v_new])

        F = np.eye(4)
        F[0, 2] = -v * np.sin(theta) * self.dt
        F[0, 3] = np.cos(theta) * self.dt
        F[1, 2] = v * np.cos(theta) * self.dt
        F[1, 3] = np.sin(theta) * self.dt
        F[2, 3] = (np.tan(delta) / self.L) * self.dt
        
        self.P = F @ self.P @ F.T + self.Q

        # 2. CORRECTION (GPS)
        if hasattr(self, 'z_gps'):
            H_gps = np.zeros((2, 4))
            H_gps[0, 0] = 1; H_gps[1, 1] = 1
            y_res = self.z_gps - H_gps @ self.x
            S = H_gps @ self.P @ H_gps.T + self.R_gps
            K = self.P @ H_gps.T @ np.linalg.inv(S)
            self.x = self.x + K @ y_res
            self.P = (np.eye(4) - K @ H_gps) @ self.P
            del self.z_gps

        # 2. CORRECTION (Yaw)
        if hasattr(self, 'z_yaw'):
            H_yaw = np.zeros((1, 4))
            H_yaw[0, 2] = 1
            z = np.array([self.z_yaw])
            y_res = z - H_yaw @ self.x
            y_res[0] = (y_res[0] + np.pi) % (2 * np.pi) - np.pi # נרמול זווית
            S = H_yaw @ self.P @ H_yaw.T + self.R_yaw
            K = self.P @ H_yaw.T @ np.linalg.inv(S)
            self.x = self.x + K @ y_res
            self.P = (np.eye(4) - K @ H_yaw) @ self.P

        # 2. CORRECTION (Velocity)
        if hasattr(self, 'measured_v_from_wheels'):
            H_vel = np.zeros((1, 4))
            H_vel[0, 3] = 1
            z = np.array([self.measured_v_from_wheels])
            y_res = z - H_vel @ self.x
            S = H_vel @ self.P @ H_vel.T + self.R_vel
            K = self.P @ H_vel.T @ np.linalg.inv(S)
            self.x = self.x + K @ y_res
            self.P = (np.eye(4) - K @ H_vel) @ self.P

        # --- 3. חישוב והדפסת שגיאות ---
        if self.ground_truth is not None:
            # חישוב השגיאה הרגעית (הפרש)
            error = self.x - self.ground_truth
            
            # טיפול מיוחד בזווית (שהשגיאה לא תהיה 350 מעלות במקום -10)
            error[2] = (error[2] + np.pi) % (2 * np.pi) - np.pi

            # עדכון מוני ה-RMSE
            self.rmse_sum_sq += error ** 2
            self.rmse_count += 1
            
            # חישוב ה-RMSE הנוכחי
            current_rmse = np.sqrt(self.rmse_sum_sq / self.rmse_count)

            # הדפסה צבעונית ויפה ללוג
            self.get_logger().info(
                f'\n--- EKF Evaluation ---\n'
                f'Pos Error: x={error[0]:.2f}, y={error[1]:.2f} (m)\n'
                f'RMSE:      x={current_rmse[0]:.2f}, y={current_rmse[1]:.2f} (m)\n'
                f'----------------------'
            )
        else:
            self.get_logger().info('Waiting for Ground Truth to calculate error...', throttle_duration_sec=2)

        # 4. Publish Estimated State
        output = Float64MultiArray()
        data = [0.0] * 12
        data[0], data[1] = self.x[0], self.x[1]
        data[5] = self.x[2]
        data[6] = self.x[3] * np.cos(self.x[2])
        data[7] = self.x[3] * np.sin(self.x[2])
        output.data = data
        self.pub_estimated.publish(output)

def main(args=None):
    rclpy.init(args=args)
    node = EKFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()