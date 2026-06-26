import os, sys
LIB="/opt/zsrobot/genisom_l1_sdk/lib/zsl-1w/x86_64"
sys.path.insert(0, LIB)
os.environ["LD_LIBRARY_PATH"]=LIB+":"+os.environ.get("LD_LIBRARY_PATH","")
import mc_sdk_zsl_1w_py, time
app = mc_sdk_zsl_1w_py.HighLevel()
app.initRobot("192.168.168.100", 43988, "192.168.168.168")  # IPC, port, robot
time.sleep(1)
ok = app.checkConnect()
print("checkConnect() =>", ok)
