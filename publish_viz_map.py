#!/usr/bin/env python3
# 다운샘플 지도(map_viz.pcd)를 /viz_map (map 프레임)으로 주기 발행 → rviz 시각화용
import numpy as np, sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

PCD = sys.argv[1] if len(sys.argv)>1 else "/opt/zsrobot/map_viz.pcd"

def load_pcd_xyzi(path):
    with open(path,'rb') as f:
        hdr=b""
        while True:
            line=f.readline(); hdr+=line
            if line.startswith(b"DATA"): break
        n=int([l for l in hdr.split(b"\n") if l.startswith(b"POINTS")][0].split()[1])
        data=np.frombuffer(f.read(n*16),dtype=np.float32).reshape(n,4)
    return data

class VizMap(Node):
    def __init__(self):
        super().__init__('viz_map_publisher')
        self.pts=load_pcd_xyzi(PCD)
        self.get_logger().info(f"viz map loaded: {len(self.pts)} pts → /viz_map (frame map)")
        self.pub=self.create_publisher(PointCloud2,'/viz_map',1)
        self.create_timer(1.0,self.tick)
    def tick(self):
        h=Header(); h.frame_id='map'; h.stamp=self.get_clock().now().to_msg()
        msg=PointCloud2(); msg.header=h; msg.height=1; msg.width=len(self.pts)
        msg.fields=[PointField(name=n,offset=o,datatype=PointField.FLOAT32,count=1)
                    for n,o in [('x',0),('y',4),('z',8),('intensity',12)]]
        msg.is_bigendian=False; msg.point_step=16; msg.row_step=16*len(self.pts)
        msg.is_dense=True; msg.data=self.pts.astype(np.float32).tobytes()
        self.pub.publish(msg)

def main():
    rclpy.init(); n=VizMap()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: rclpy.shutdown()
if __name__=="__main__": main()
