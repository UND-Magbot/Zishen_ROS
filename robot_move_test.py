import os,sys,time
LIB="/opt/zsrobot/genisom_l1_sdk/lib/zsl-1w/x86_64"
sys.path.insert(0,LIB); os.environ["LD_LIBRARY_PATH"]=LIB
import mc_sdk_zsl_1w_py
app=mc_sdk_zsl_1w_py.HighLevel()
app.initRobot("192.168.168.100",43988,"192.168.168.168")
for i in range(50):
    if app.checkConnect(): print(">> 연결 OK"); break
    time.sleep(0.1)
print(">> standUp (1회) + 5초 대기"); r=app.standUp(); print("   standUp ret=",r); time.sleep(5)
print(">> move 0.1 (1회) + 2초"); r=app.move(0.1,0.0,0.0); print("   move ret=",r); time.sleep(2)
print(">> stop"); app.move(0.0,0.0,0.0); time.sleep(1.5)
print(">> lieDown"); app.lieDown(); time.sleep(4)
print(">> 완료")
