#!/usr/bin/env python3
# /cmd_vel → 로봇 SDK move() 브리지 + 로봇 다리 odometry 발행 (표준 Nav2 odom 트리)
#  - 시작 시 일어서기 + 50Hz 연속 move (무통신 자동엎드림 방지)
#  - SDK 상태 → /odom/mc_odom + odom→base_link TF (NaN 보호)
import os, sys, time, math
LIB = "/opt/zsrobot/genisom_l1_sdk/lib/zsl-1w/x86_64"
sys.path.insert(0, LIB); os.environ["LD_LIBRARY_PATH"] = LIB
import mc_sdk_zsl_1w_py
import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

CMD_TOPIC = sys.argv[1] if len(sys.argv) > 1 else "/cmd_vel"
MAX_VX = 0.4; MAX_VY = 0.2; MAX_WZ = 0.6
CMD_TIMEOUT = 0.5

def clamp(v, lo, hi): return max(lo, min(hi, v))
def finite(a):
    try: return all(math.isfinite(float(x)) for x in a)
    except Exception: return False

class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_sdk_bridge')
        self.vx = self.vy = self.wz = 0.0
        self.last_cmd = 0.0
        self.app = mc_sdk_zsl_1w_py.HighLevel()
        self.app.initRobot("192.168.168.100", 43988, "192.168.168.168")
        self.get_logger().info("연결 대기...")
        for i in range(50):
            if self.app.checkConnect(): break
            time.sleep(0.1)
        self.get_logger().info("연결 OK → 일어서기")
        self.app.standUp(); time.sleep(5)
        self.get_logger().info("준비 완료. /cmd_vel 대기 중")
        # odom 발행
        self.odom_pub = self.create_publisher(Odometry, '/odom/mc_odom', 10)
        self.tf_br = TransformBroadcaster(self)
        self.create_timer(0.02, self.pub_odom)   # 50Hz
        # 제어
        self.create_subscription(Twist, CMD_TOPIC, self.cb, 10)
        self.get_logger().info(f"구독 토픽: {CMD_TOPIC}")
        self.create_timer(0.02, self.stream)     # 50Hz
        # ── 관제 브리지 연동 훅 ──
        #  STAND/SIT 요청 수신 + 배터리 발행 (SDK 소유는 이 노드 하나로 유지)
        self.motion_mode = "stand"
        self.create_subscription(String, '/zishen/motion', self.motion_cb, 10)
        self.batt_pub = self.create_publisher(String, '/zishen/battery', 10)
        # genisom SDK: getBatteryPower() → uint32 0~100 (배터리 잔량 %)
        self._batt_fn = getattr(self.app, "getBatteryPower", None)
        self.create_timer(2.0, self.pub_battery)  # 0.5Hz

    def cb(self, msg):
        self.vx = clamp(msg.linear.x, -MAX_VX, MAX_VX)
        self.vy = clamp(msg.linear.y, -MAX_VY, MAX_VY)
        self.wz = clamp(msg.angular.z, -MAX_WZ, MAX_WZ)
        self.last_cmd = time.time()

    def stream(self):
        # SIT 모드면 move 안 보냄 → 로봇이 앉은 상태 유지 (관제 SIT 명령)
        if self.motion_mode == "sit":
            return
        if time.time() - self.last_cmd > CMD_TIMEOUT:
            self.vx = self.vy = self.wz = 0.0
        # yaw 데드밴드 보정: SDK는 |yaw| 0.1~3.0만 받음. 작은 회전을 최소 0.1로 스냅 (미세 조향 가능)
        wz = self.wz
        if 0.0 < abs(wz) < 0.1:
            wz = math.copysign(0.1, wz)
        self.app.move(self.vx, self.vy, wz)

    def motion_cb(self, msg):
        # 관제 STAND/SIT → genisom SDK (stream 타이머와 같은 단일 스레드라 충돌 없음)
        what = (msg.data or "").strip().lower()
        if what == "sit":
            self.motion_mode = "sit"
            try: self.app.move(0.0, 0.0, 0.0); time.sleep(0.2); self.app.lieDown()
            except Exception as e: self.get_logger().warn(f"SIT 실패: {e}")
            self.get_logger().info("관제 SIT → 앉기")
        elif what == "stand":
            try: self.app.standUp()
            except Exception as e: self.get_logger().warn(f"STAND 실패: {e}")
            self.motion_mode = "stand"
            self.get_logger().info("관제 STAND → 일어서기")

    def pub_battery(self):
        # getBatteryPower() → 0~100 % (Zishen 단일 배터리). 관제 STATUS 응답용 → /zishen/battery
        #   관제(비듀얼 로봇)는 bat["SOC"]로 배터리% 표시 + 자동충전복귀 판단.
        if self._batt_fn is None:
            return
        try:
            soc = int(self._batt_fn())
        except Exception:
            return
        if not (0 <= soc <= 100):   # 깨진 값 보호
            return
        batt = {"SOC": float(soc), "Charging": False}   # SDK에 충전상태 API 없음 → False
        m = String(); m.data = json.dumps(batt)
        self.batt_pub.publish(m)

    def pub_odom(self):
        try:
            p = self.app.getPosition(); q = self.app.getQuaternion()
            v = self.app.getBodyVelocity(); g = self.app.getBodyGyro()
        except Exception:
            return
        # NaN/무효 보호 — 깨진 값은 발행 안 함 (TF 트리 보호)
        if not (finite(p) and finite(q)): return
        if abs(float(q[0]))+abs(float(q[1]))+abs(float(q[2]))+abs(float(q[3])) < 1e-6: return
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = now; t.header.frame_id = 'odom'; t.child_frame_id = 'base_link'
        t.transform.translation.x = float(p[0]); t.transform.translation.y = float(p[1]); t.transform.translation.z = float(p[2])
        t.transform.rotation.w = float(q[0]); t.transform.rotation.x = float(q[1])
        t.transform.rotation.y = float(q[2]); t.transform.rotation.z = float(q[3])
        self.tf_br.sendTransform(t)
        od = Odometry()
        od.header.stamp = now; od.header.frame_id = 'odom'; od.child_frame_id = 'base_link'
        od.pose.pose.position.x = float(p[0]); od.pose.pose.position.y = float(p[1]); od.pose.pose.position.z = float(p[2])
        od.pose.pose.orientation.w = float(q[0]); od.pose.pose.orientation.x = float(q[1])
        od.pose.pose.orientation.y = float(q[2]); od.pose.pose.orientation.z = float(q[3])
        if finite(v): od.twist.twist.linear.x = float(v[0]); od.twist.twist.linear.y = float(v[1])
        if finite(g) and len(g) >= 3: od.twist.twist.angular.z = float(g[2])
        self.odom_pub.publish(od)

def main():
    rclpy.init()
    n = CmdVelBridge()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.get_logger().info("종료 → 앉기")
        try: n.app.move(0.0,0.0,0.0); time.sleep(0.3); n.app.lieDown(); time.sleep(3)
        except Exception: pass
        rclpy.shutdown()

if __name__ == "__main__":
    main()
