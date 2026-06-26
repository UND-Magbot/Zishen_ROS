import rclpy, time
from rclpy.node import Node
from geometry_msgs.msg import Twist
class M(Node):
    def __init__(self):
        super().__init__('cmd_monitor')
        self.create_subscription(Twist,'/cmd_vel_smoothed',self.cb,10)
        self.f=open('/tmp/cmd_log.txt','w')
    def cb(self,m):
        self.f.write(f"{time.time():.1f} vx={m.linear.x:+.3f} vy={m.linear.y:+.3f} wz={m.angular.z:+.3f}\n"); self.f.flush()
rclpy.init(); rclpy.spin(M())
