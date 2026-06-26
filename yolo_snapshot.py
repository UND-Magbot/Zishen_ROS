#!/usr/bin/env python3
# 로봇 카메라 RTSP에서 1프레임 잡아 YOLO11n(nano)로 객체탐지 → 주석 이미지 저장
import sys, cv2
from ultralytics import YOLO

RTSP = "rtsp://192.168.168.168:8554/test"
OUT  = sys.argv[1] if len(sys.argv) > 1 else "/tmp/yolo_out.jpg"

model = YOLO("/opt/zsrobot/yolo11n.pt")   # 없으면 자동 다운로드

cap = cv2.VideoCapture(RTSP, cv2.CAP_FFMPEG)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
ok = False
for _ in range(30):           # 스트림 안정화 위해 몇 프레임 버림
    ok, frame = cap.read()
    if ok: break
cap.release()
if not ok:
    print("프레임 못 받음"); sys.exit(1)

res = model.predict(frame, imgsz=640, conf=0.35, verbose=False)[0]
annotated = res.plot()
cv2.imwrite(OUT, annotated)

# 탐지 요약
names = res.names
counts = {}
for c in res.boxes.cls.tolist():
    n = names[int(c)]; counts[n] = counts.get(n,0)+1
print(f"탐지 {len(res.boxes)}개: " + (", ".join(f"{k}x{v}" for k,v in counts.items()) if counts else "없음"))
print(f"저장: {OUT}")
