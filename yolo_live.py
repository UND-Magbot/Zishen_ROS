#!/usr/bin/env python3
# 로봇 RTSP 카메라 → YOLO 실시간 객체인식 → 웹(MJPEG) 송출  (저지연 버전)
#   브라우저에서  http://<IPC_IP>:8090  접속.
#   venv 격리 실행:  /opt/zsrobot/yolo_venv/bin/python /opt/zsrobot/yolo_live.py
#
# 저지연 핵심: "읽기 스레드"와 "추론 스레드"를 분리.
#   - 읽기 스레드: RTSP 버퍼를 계속 비우며 항상 '최신 1프레임'만 보관 → 백로그 없음
#   - 추론 스레드: 늘 최신 프레임만 처리 → 지연이 '추론 1회 시간'으로 고정(누적 안 됨)
import os
# FFmpeg 저지연: TCP, 버퍼링 끔, 지연 0
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = \
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0"
import threading, time, cv2
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ultralytics import YOLO

RTSP = "rtsp://192.168.168.168:8554/test"
MODEL = "/opt/zsrobot/yolo11n.pt"
PORT = 8090
CONF = 0.30
IMGSZ = 512          # 작을수록 빠름(지연↓). 640=정확/느림, 320=빠름/덜정확

model = YOLO(MODEL)

latest_frame = None          # 최신 원본 프레임(읽기 스레드가 갱신)
frame_seq = 0
frame_lock = threading.Lock()
latest_jpeg = None           # 최신 주석 프레임(JPEG bytes, 추론 스레드가 갱신)
out_lock = threading.Lock()
fps = 0.0

def grabber():
    """RTSP를 최대한 빨리 읽어 버퍼를 비우고 최신 프레임만 유지."""
    global latest_frame, frame_seq
    while True:
        cap = cv2.VideoCapture(RTSP, cv2.CAP_FFMPEG)
        try: cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception: pass
        if not cap.isOpened():
            print("RTSP 열기 실패, 2초 후 재시도"); time.sleep(2); continue
        print("RTSP 연결됨")
        while True:
            ok, frame = cap.read()
            if not ok:
                print("프레임 끊김 → 재연결"); break
            with frame_lock:
                latest_frame = frame
                frame_seq += 1
        cap.release()

def inferer():
    """항상 '가장 최신' 프레임만 추론 → 지연 누적 방지."""
    global latest_jpeg, fps
    last_seq = -1
    t0 = time.time()
    while True:
        with frame_lock:
            if frame_seq == last_seq or latest_frame is None:
                frame = None
            else:
                frame = latest_frame; last_seq = frame_seq
        if frame is None:
            time.sleep(0.003); continue
        res = model.predict(frame, imgsz=IMGSZ, conf=CONF, verbose=False)[0]
        annotated = res.plot()
        dt = time.time() - t0; t0 = time.time()
        if dt > 0: fps = 0.9*fps + 0.1*(1.0/dt)
        cv2.putText(annotated, f"{fps:4.1f} FPS  {len(res.boxes)} obj",
                    (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0,255,0), 2)
        ok2, buf = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok2:
            with out_lock:
                latest_jpeg = buf.tobytes()

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            html = b"<html><body style='margin:0;background:#111'>" \
                   b"<img src='/stream' style='width:100%'></body></html>"
            self.send_response(200); self.send_header("Content-Type","text/html")
            self.send_header("Content-Length",str(len(html))); self.end_headers()
            self.wfile.write(html); return
        if self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type","multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control","no-store"); self.end_headers()
            last = None
            try:
                while True:
                    with out_lock: jp = latest_jpeg
                    if jp is None or jp is last:
                        time.sleep(0.005); continue
                    last = jp
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jp)}\r\n\r\n".encode())
                    self.wfile.write(jp); self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                return
        self.send_response(404); self.end_headers()

if __name__ == "__main__":
    threading.Thread(target=grabber, daemon=True).start()
    threading.Thread(target=inferer, daemon=True).start()
    print(f"실시간 스트림: http://0.0.0.0:{PORT}  (브라우저에서 IPC IP로 접속)")
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
