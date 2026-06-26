#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
관제 Backend 흉내내는 테스트 클라이언트.
zishen_receiver.py(UDP 40000)로 action을 쏴서 응답을 확인한다.
관제 서버 없이 브리지 동작을 검증할 때 사용.

사용:
  python3 /opt/zsrobot/kanje_test_client.py POSITION
  python3 /opt/zsrobot/kanje_test_client.py STATUS
  python3 /opt/zsrobot/kanje_test_client.py NAV_STATUS
  python3 /opt/zsrobot/kanje_test_client.py NAV 1 2.0 1.5 0.0      # idx x y yaw
  python3 /opt/zsrobot/kanje_test_client.py STAND
  python3 /opt/zsrobot/kanje_test_client.py SIT
  python3 /opt/zsrobot/kanje_test_client.py UP
  python3 /opt/zsrobot/kanje_test_client.py MAPPING_ALIGNED
  python3 /opt/zsrobot/kanje_test_client.py poll               # POSITION+NAV_STATUS 1초마다 반복
"""
import socket, json, sys, time

IP = "127.0.0.1"   # IPC에서 로컬 테스트. 관제 PC에서 하면 IPC IP로.
PORT = 40000
WAIT_REPLY = {"POSITION", "STATUS", "NAV_STATUS", "NAV", "INIT_POSE",
              "MAPPING_ODOM", "MAPPING_CLOUD", "MAPPING_ALIGNED"}

def send(msg, want_reply):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    s.sendto(json.dumps(msg).encode(), (IP, PORT))
    if want_reply:
        try:
            data, _ = s.recvfrom(65535)
            r = json.loads(data.decode())
            if isinstance(r, dict) and r.get("points"):
                r["points"] = f"[{len(r['points'])}점 생략]"
            print("  ←", json.dumps(r, ensure_ascii=False))
        except socket.timeout:
            print("  ← (응답 없음/타임아웃)")
    s.close()

def one(args):
    action = args[0].upper()
    msg = {"action": action}
    if action == "NAV":
        msg.update(idx=int(args[1]), x=float(args[2]), y=float(args[3]), yaw=float(args[4]))
    elif action == "INIT_POSE":
        msg["items"] = {"PosX": float(args[1]), "PosY": float(args[2]), "PosZ": 0.0, "Yaw": float(args[3])}
    print("→", msg)
    send(msg, action in WAIT_REPLY)

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__); sys.exit()
    if sys.argv[1] == "poll":
        while True:
            one(["POSITION"]); one(["NAV_STATUS"]); time.sleep(1.0)
    else:
        one(sys.argv[1:])
