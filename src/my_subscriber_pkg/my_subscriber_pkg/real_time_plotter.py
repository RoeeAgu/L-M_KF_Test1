import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import matplotlib.pyplot as plt
import numpy as np

class RealTimePlotter(Node):
    def __init__(self):
        super().__init__('real_time_plotter')
        self.get_logger().info('Plotter Node Started! Saving plots to "live_plot.png"...')

        # משתנים לאגירת נתונים
        self.gt_x, self.gt_y = [], []
        self.est_x, self.est_y = [], []
        self.errors = []
        self.time_steps = []
        self.counter = 0

        # משתנים זמניים לסנכרון (מחכים שיהיה לנו זוג נתונים)
        self.current_gt = None
        self.current_est = None

        # Subscribers
        self.create_subscription(Float64MultiArray, '/robot/full_state', self.gt_callback, 10)
        self.create_subscription(Float64MultiArray, '/robot/estimated_state', self.est_callback, 10)

        # הגדרת הגרף
        self.fig, (self.ax1, self.ax2) = plt.subplots(2, 1, figsize=(8, 10))
        plt.ion() # Interactive mode on (למי שיש תצוגה)
        
        # טיימר לעדכון הגרף (כל חצי שנייה כדי לא להכביד)
        self.create_timer(0.5, self.update_plot)

    def gt_callback(self, msg):
        # שמירת מיקום האמת הנוכחי
        if len(msg.data) >= 2:
            self.current_gt = (msg.data[0], msg.data[1]) # x, y

    def est_callback(self, msg):
        # שמירת השערוך הנוכחי
        if len(msg.data) >= 2:
            self.current_est = (msg.data[0], msg.data[1]) # x, y

    def update_plot(self):
        # אם יש לנו זוג נתונים עדכני (GT ו-EST), נוסיף להיסטוריה
        if self.current_gt and self.current_est:
            gx, gy = self.current_gt
            ex, ey = self.current_est
            
            self.gt_x.append(gx)
            self.gt_y.append(gy)
            self.est_x.append(ex)
            self.est_y.append(ey)
            
            # חישוב שגיאת מרחק (Distance Error)
            dist_error = np.sqrt((gx - ex)**2 + (gy - ey)**2)
            self.errors.append(dist_error)
            
            self.counter += 1
            self.time_steps.append(self.counter)
            
            # ניקוי זמני
            self.current_gt = None
            self.current_est = None

            # --- ציור הגרפים ---
            self.ax1.clear()
            self.ax2.clear()

            # גרף 1: מסלול
            self.ax1.set_title("Real-Time Trajectory: Ground Truth vs EKF")
            self.ax1.plot(self.gt_x, self.gt_y, 'g.-', label='Ground Truth', markersize=2)
            self.ax1.plot(self.est_x, self.est_y, 'r--', label='EKF Estimate')
            self.ax1.legend()
            self.ax1.set_xlabel("X [m]")
            self.ax1.set_ylabel("Y [m]")
            self.ax1.grid(True)

            # גרף 2: שגיאה
            self.ax2.set_title("Position Error over Time")
            self.ax2.plot(self.time_steps, self.errors, 'b-')
            self.ax2.set_xlabel("Time Steps")
            self.ax2.set_ylabel("Error [m]")
            self.ax2.grid(True)

            # שמירה לקובץ (בתיקייה שאתה רואה בווינדוס!)
            # ה-try/except נועד למנוע קריסה אם הקובץ פתוח בדיוק
            try:
                plt.savefig('live_plot.png')
            except:
                pass

            # אם יש מסך מוגדר (X11), זה יציג חלון. אם לא - זה רק ישמור קובץ
            try:
                plt.pause(0.01)
            except:
                pass

def main(args=None):
    rclpy.init(args=args)
    node = RealTimePlotter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()