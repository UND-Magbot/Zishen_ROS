#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Zishen 관제 브리지 (M20 robot_receiver 드롭인 대체)

관제 Backend는 M20과 똑같이 UDP 40000으로 단순 action JSON을 보냄.
이 노드가 IPC(=Zishen 연산부)에서 ROS2 노드로 돌면서
  M20 ASDU 대신 →  Nav2 / cmd_vel / TF / localization 으로 변환한다.
→ 관제 Backend는 한 글자도 안 바꿈. Zishen이 그냥 또 하나의 로봇으로 붙음.

[Backend ↔ 브리지 계약 (robot_receiver.py와 동일)]
  요청(UDP 40000, JSON):
    {"action":"POSITION"}        → {"x","y","yaw","timestamp"}
    {"action":"STATUS"}          → {"BatteryStatus","ChargeStatus","DeviceTemperature","BasicStatus"}
    {"action":"NAV_STATUS"}      → {"status","timestamp"}   (0=정지/도착, !=0=이동중, 255=일시정지)
    {"action":"NAV","idx","x","y","yaw"} → ack {"ack":true,"idx"}  + Nav2 goal 전송
    {"action":"STAND"|"SIT"}     → genisom 일어서기/앉기 (cmd_vel_bridge 경유)
    {"action":"UP/DOWN/LEFT/RIGHT/LEFTTURN/RIGHTTURN"} → 수동 jog (Twist)
    {"action":"STOP"}            → 정지 + nav 취소
    {"action":"CANCEL_NAV"}      → nav 취소
    {"action":"INIT_POSE","items":{PosX,PosY,PosZ,Yaw}} → /initialpose 발행
    {"action":"SLOW/NORMAL/FAST"}→ jog 속도 스케일
    {"action":"MAPPING_ODOM"}    → {"type":"odom","x","y","yaw"}
    {"action":"MAPPING_CLOUD"}   → {"type":"cloud","count","points":[[x,y]...]}
    {"action":"MAPPING_ALIGNED"} → {"type":"aligned","count","points":[[x,y]...]}
    {"action":"WAKE"|"FRONTON"|...} → no-op (Zishen 해당 기능 없으면 무시)

실행 (IPC, 자율주행 스택 떠 있는 상태에서 별도 터미널):
  source /opt/ros/humble/setup.bash
  source /opt/zsrobot/zsrobot_ws/install/setup.bash
  source /opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=89
  python3 /opt/zsrobot/zishen_receiver.py
"""
import json, socket, threading, time, math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
import sensor_msgs_py.point_cloud2 as pc2

# ===================== 설정 =====================
LISTEN_HOST = "0.0.0.0"
LISTEN_PORT = 40000              # 관제 Backend RECEIVER_PORT (action JSON 채널)
ASDU_PORT = 30000               # 관제가 ROBOT_IP로 직접 ASDU 보내는 채널 (init_pose 등)
                                 #  → Zishen은 IPC=로봇이므로 관제 ROBOT_IP=IPC, 이 포트로 받음

MAP_FRAME = "map"
BASE_FRAME = "base_link"
NAV2_ACTION = "navigate_to_pose"

JOG_TOPIC = "/cmd_vel_smoothed"  # 수동 jog Twist 발행 (cmd_vel_bridge가 구독하는 토픽)
INITPOSE_TOPIC = "/initialpose"  # 위치 초기화 (PoseWithCovarianceStamped)
MOTION_TOPIC = "/zishen/motion"  # cmd_vel_bridge에 stand/sit 요청 (String)
BATTERY_TOPIC = "/zishen/battery"  # cmd_vel_bridge가 발행하는 배터리 JSON(String)

ODOM_TOPIC = "/odom/localization_odom"   # MAPPING_ODOM / POSITION 폴백
CLOUD_TOPIC = "/global_map_points"        # MAPPING_CLOUD (로드된 맵). 매핑중이면 /world_points
ALIGNED_TOPIC = "/aligned_points"         # MAPPING_ALIGNED (실시간 정합 스캔)

# jog 속도 (NORMAL 기준), SLOW/FAST는 스케일
JOG_VX, JOG_VY, JOG_WZ = 0.3, 0.2, 0.5
CLOUD_MAX_POINTS = 1200          # UDP 64KB 제한 → 점 수 상한 (다운샘플)

NAV_STATUS_MOVING = 3            # 이동중 (Backend는 !=0 이면 이동으로 인식)
NAV_STATUS_IDLE = 0             # 정지/도착


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))   # x,y,z,w

def quat_to_yaw(x, y, z, w):
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


class ZishenBridge(Node):
    def __init__(self):
        super().__init__("zishen_kanje_bridge")
        self.cb = ReentrantCallbackGroup()

        # ── TF (POSITION 용) ──
        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ── 퍼블리셔 ──
        self.jog_pub = self.create_publisher(Twist, JOG_TOPIC, 10)
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, INITPOSE_TOPIC, 10)
        self.motion_pub = self.create_publisher(String, MOTION_TOPIC, 10)

        # ── 서브스크라이버 ──
        self.create_subscription(String, BATTERY_TOPIC, self._on_battery, 10, callback_group=self.cb)
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, 10, callback_group=self.cb)
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        qos_map = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
        self.create_subscription(PointCloud2, CLOUD_TOPIC, self._on_cloud, qos_map, callback_group=self.cb)
        self.create_subscription(PointCloud2, ALIGNED_TOPIC, self._on_aligned, 5, callback_group=self.cb)

        # ── Nav2 액션 클라이언트 ──
        self.nav_client = ActionClient(self, NavigateToPose, NAV2_ACTION, callback_group=self.cb)

        # ── 상태 ──
        self._lock = threading.Lock()
        self._battery = {}
        self._charge = {"state": 0, "error_code": 0, "timestamp": 0}
        self._odom_xy_yaw = None
        self._cloud_pts = []
        self._aligned_pts = []
        self._nav_status = NAV_STATUS_IDLE
        self._nav_goal_handle = None
        self._speed_scale = 1.0
        self._jog_timer = None

        self.get_logger().info(f"Zishen 관제 브리지 시작 — UDP {LISTEN_PORT} 대기")

    # ───────── ROS 콜백 ─────────
    def _on_battery(self, msg):
        try:
            with self._lock:
                self._battery = json.loads(msg.data)
        except Exception:
            pass

    def _on_odom(self, msg):
        p = msg.pose.pose.position; o = msg.pose.pose.orientation
        with self._lock:
            self._odom_xy_yaw = (round(p.x, 4), round(p.y, 4),
                                 round(quat_to_yaw(o.x, o.y, o.z, o.w), 4))

    def _cloud_to_xy(self, msg, max_pts):
        pts = []
        try:
            allp = list(pc2.read_points(msg, field_names=("x", "y"), skip_nans=True))
            step = max(1, len(allp) // max_pts)
            for i in range(0, len(allp), step):
                x, y = allp[i]
                pts.append([round(float(x), 3), round(float(y), 3)])
        except Exception as e:
            self.get_logger().warn(f"cloud 변환 실패: {e}")
        return pts

    def _on_cloud(self, msg):
        pts = self._cloud_to_xy(msg, CLOUD_MAX_POINTS)
        with self._lock:
            self._cloud_pts = pts

    def _on_aligned(self, msg):
        pts = self._cloud_to_xy(msg, CLOUD_MAX_POINTS)
        with self._lock:
            self._aligned_pts = pts

    # ───────── 위치 (TF 우선, odom 폴백) ─────────
    def get_position(self):
        try:
            from rclpy.time import Time
            tf = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
            t = tf.transform.translation; q = tf.transform.rotation
            return {"x": round(t.x, 4), "y": round(t.y, 4),
                    "yaw": round(quat_to_yaw(q.x, q.y, q.z, q.w), 4),
                    "timestamp": time.time()}
        except Exception:
            with self._lock:
                o = self._odom_xy_yaw
            if o:
                return {"x": o[0], "y": o[1], "yaw": o[2], "timestamp": time.time()}
            return {"x": 0.0, "y": 0.0, "yaw": 0.0, "timestamp": 0}

    # ───────── Nav2 ─────────
    def send_nav(self, x, y, yaw):
        # UDP 수신 스레드를 막지 않도록 별도 스레드에서 실행 (ack는 호출측에서 이미 즉시 응답함)
        threading.Thread(target=self._send_nav_impl,
                         args=(x, y, yaw), daemon=True).start()

    def _send_nav_impl(self, x, y, yaw):
        with self._lock:
            self._nav_status = NAV_STATUS_MOVING   # 즉시 '이동중'으로 표시
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("Nav2 액션 서버 없음 (navigate_to_pose)")
            with self._lock:
                self._nav_status = NAV_STATUS_IDLE
            return
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = MAP_FRAME
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x); ps.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        ps.pose.orientation.x = qx; ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz; ps.pose.orientation.w = qw
        goal.pose = ps
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn("Nav2 goal 거부됨")
            with self._lock:
                self._nav_status = NAV_STATUS_IDLE
            return
        with self._lock:
            self._nav_goal_handle = gh
        gh.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, fut):
        # 도착/실패/취소 모두 status=0 으로 → Backend가 연속 0회로 도착 판정
        with self._lock:
            self._nav_status = NAV_STATUS_IDLE
            self._nav_goal_handle = None
        self.get_logger().info("Nav2 goal 종료 → NAV_STATUS=0")

    def cancel_nav(self):
        with self._lock:
            gh = self._nav_goal_handle
            self._nav_status = NAV_STATUS_IDLE
        if gh is not None:
            gh.cancel_goal_async()

    # ───────── jog (수동 이동) ─────────
    def _pub_twist(self, vx, vy, wz, hold=0.6):
        t = Twist()
        t.linear.x = vx * self._speed_scale
        t.linear.y = vy * self._speed_scale
        t.angular.z = wz * self._speed_scale
        self.jog_pub.publish(t)
        # hold 후 자동 정지 (관제 jog는 짧은 펄스)
        if self._jog_timer is not None:
            self._jog_timer.cancel()
        self._jog_timer = threading.Timer(hold, lambda: self.jog_pub.publish(Twist()))
        self._jog_timer.daemon = True
        self._jog_timer.start()

    def stop(self):
        if self._jog_timer is not None:
            self._jog_timer.cancel()
        self.jog_pub.publish(Twist())

    def motion(self, what):   # "stand" / "sit"
        m = String(); m.data = what
        self.motion_pub.publish(m)

    def init_pose(self, items):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(items.get("PosX", 0.0))
        msg.pose.pose.position.y = float(items.get("PosY", 0.0))
        qx, qy, qz, qw = yaw_to_quat(float(items.get("Yaw", 0.0)))
        msg.pose.pose.orientation.x = qx; msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz; msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        self.initpose_pub.publish(msg)

    # ───────── 스냅샷 (UDP 응답용) ─────────
    def snap_status(self):
        with self._lock:
            return {"BatteryStatus": dict(self._battery),
                    "ChargeStatus": dict(self._charge),
                    "DeviceTemperature": {},
                    "BasicStatus": {}}

    def snap_nav(self):
        with self._lock:
            return {"status": self._nav_status, "timestamp": time.time()}

    def snap_mapping(self, kind):
        with self._lock:
            if kind == "MAPPING_ODOM":
                o = self._odom_xy_yaw
                if not o: return {}
                return {"type": "odom", "x": o[0], "y": o[1], "yaw": o[2]}
            if kind == "MAPPING_CLOUD":
                return {"type": "cloud", "count": len(self._cloud_pts), "points": self._cloud_pts}
            if kind == "MAPPING_ALIGNED":
                return {"type": "aligned", "count": len(self._aligned_pts), "points": self._aligned_pts}
        return {}


# ===================== UDP 서버 =====================
def udp_server(node: ZishenBridge):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_HOST, LISTEN_PORT))
    sock.settimeout(0.5)
    node.get_logger().info(f"UDP 명령 수신 대기 ({LISTEN_HOST}:{LISTEN_PORT})")

    def reply(obj, addr):
        try:
            payload = json.dumps(obj).encode("utf-8")
            if len(payload) > 60000:   # UDP 안전 한도 → 빈 클라우드로 대체
                payload = b'{"type":"cloud","count":0,"points":[]}'
            sock.sendto(payload, addr)
        except Exception as e:
            node.get_logger().warn(f"reply 실패: {e}")

    while rclpy.ok():
        try:
            data, addr = sock.recvfrom(4096)
            msg = json.loads(data.decode("utf-8"))
            action = msg.get("action")

            # ---- 폴링 (즉시 응답) ----
            if action == "POSITION":
                reply(node.get_position(), addr)
            elif action == "STATUS":
                reply(node.snap_status(), addr)
            elif action == "NAV_STATUS":
                reply(node.snap_nav(), addr)
            elif action in ("MAPPING_ODOM", "MAPPING_CLOUD", "MAPPING_ALIGNED"):
                reply(node.snap_mapping(action), addr)
            # ---- 명령 ----
            elif action == "NAV":
                idx = int(msg.get("idx", 1))
                reply({"ack": True, "idx": idx}, addr)   # 먼저 ack (Backend 2초 타임아웃 보호)
                node.send_nav(msg.get("x", 0.0), msg.get("y", 0.0), msg.get("yaw", 0.0))
            elif action == "CANCEL_NAV":
                node.cancel_nav()
            elif action == "STOP":
                node.cancel_nav(); node.stop()
            elif action == "STAND":
                node.motion("stand")
            elif action == "SIT":
                node.motion("sit")
            elif action == "UP":
                node._pub_twist(JOG_VX, 0, 0)
            elif action == "DOWN":
                node._pub_twist(-JOG_VX, 0, 0)
            elif action == "LEFT":
                node._pub_twist(0, JOG_VY, 0)
            elif action == "RIGHT":
                node._pub_twist(0, -JOG_VY, 0)
            elif action == "LEFTTURN":
                node._pub_twist(0, 0, JOG_WZ)
            elif action == "RIGHTTURN":
                node._pub_twist(0, 0, -JOG_WZ)
            elif action == "SLOW":
                node._speed_scale = 0.5
            elif action == "NORMAL":
                node._speed_scale = 1.0
            elif action == "FAST":
                node._speed_scale = 1.5
            elif action == "INIT_POSE":
                node.init_pose(msg.get("items", {}))
                reply({"status": "ok"}, addr)
            elif action in ("WAKE", "FRONTON", "FRONTOFF", "REARON", "REAROFF"):
                pass  # Zishen 미지원 → 무시
            else:
                node.get_logger().warn(f"미지원 action: {action}")

        except socket.timeout:
            continue
        except Exception as e:
            node.get_logger().warn(f"[UDP] {e}")


def asdu_server(node: ZishenBridge):
    """관제가 로봇(30000)에 직접 보내는 ASDU 처리.
    충전(Type2/24)이 Zishen엔 없으므로 의미 있는 건 init_pose(Type2101/1) 하나.
    그 외는 로그만 남기고 안전 무시 → 관제 무수정 유지.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((LISTEN_HOST, ASDU_PORT))
    except OSError as e:
        node.get_logger().warn(f"ASDU 포트 {ASDU_PORT} 바인드 실패 (직접채널 비활성): {e}")
        return
    sock.settimeout(0.5)
    node.get_logger().info(f"ASDU 직접채널 수신 대기 ({LISTEN_HOST}:{ASDU_PORT})")
    while rclpy.ok():
        try:
            data, _ = sock.recvfrom(8192)
            try:                              # 헤더 16B(EB91EB90+len+idx+0x01+7B) 뒤 JSON
                msg = json.loads(data.decode("utf-8"))
            except Exception:
                msg = json.loads(data[16:].decode("utf-8"))
            pd = msg.get("PatrolDevice", {})
            t, c = pd.get("Type"), pd.get("Command")
            items = pd.get("Items", {})
            if t == 2101 and c == 1:          # init_pose (맵 활성화 등)
                node.init_pose(items)
                node.get_logger().info(f"[ASDU] init_pose → /initialpose {items}")
            elif t == 2 and c == 24:          # 자율충전 — Zishen 충전도크 없음
                node.get_logger().info("[ASDU] 자율충전 명령 — Zishen 미지원, 무시")
            else:
                node.get_logger().info(f"[ASDU] 미지원 Type={t}/Cmd={c} 무시")
        except socket.timeout:
            continue
        except Exception as e:
            node.get_logger().warn(f"[ASDU] {e}")


def main():
    rclpy.init()
    node = ZishenBridge()
    threading.Thread(target=udp_server, args=(node,), daemon=True).start()
    threading.Thread(target=asdu_server, args=(node,), daemon=True).start()
    exec_ = MultiThreadedExecutor(num_threads=4)
    exec_.add_node(node)
    try:
        exec_.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
