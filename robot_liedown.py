import os,sys,time
LIB="/opt/zsrobot/genisom_l1_sdk/lib/zsl-1w/x86_64"
sys.path.insert(0,LIB); os.environ["LD_LIBRARY_PATH"]=LIB+":"+os.environ.get("LD_LIBRARY_PATH","")
import mc_sdk_zsl_1w_py
app=mc_sdk_zsl_1w_py.HighLevel()
app.initRobot("192.168.168.100",43988,"192.168.168.168")
time.sleep(1)
print("LIE DOWN...")
app.lieDown()
time.sleep(4)
print("done (sitting)")
