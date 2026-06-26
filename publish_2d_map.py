#!/usr/bin/env python3
# 저장된 2D 점유격자 지도(map.pgm + map.yaml) → /map (nav_msgs/OccupancyGrid) 발행
import sys, numpy as np, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose

YAML = sys.argv[1] if len(sys.argv)>1 else "/home/und/.jszr/map/map.yaml"

def read_pgm(path):
    with open(path,'rb') as f:
        assert f.readline().strip()==b'P5'
        line=f.readline()
        while line.startswith(b'#'): line=f.readline()
        w,h=map(int,line.split())
        maxv=int(f.readline()); 
        img=np.frombuffer(f.read(w*h),dtype=np.uint8).reshape(h,w)
    return img,w,h

class Map2D(Node):
    def __init__(self):
        super().__init__('map_2d_publisher')
        import os
        meta=yaml.safe_load(open(YAML))
        d=os.path.dirname(os.path.abspath(YAML))
        img,w,h=read_pgm(os.path.join(d,meta['image']))
        res=float(meta['resolution']); ox,oy,_=meta['origin']
        neg=int(meta.get('negate',0)); occ_t=float(meta['occupied_thresh']); free_t=float(meta['free_thresh'])
        # 점유도 계산 (ROS 표준)
        p=img.astype(np.float32)
        occ = p/255.0 if neg else (255.0-p)/255.0
        grid=np.full((h,w),-1,dtype=np.int8)
        grid[occ>occ_t]=100
        grid[occ<free_t]=0
        grid=np.flipud(grid)   # 이미지(상→하) vs OccupancyGrid(하→상)
        self.data=grid.reshape(-1).astype(np.int8)
        self.w,self.h,self.res,self.ox,self.oy=w,h,res,ox,oy
        self.get_logger().info(f"2D map {w}x{h} res {res} origin ({ox},{oy}) → /map")
        q=QoSProfile(depth=1); q.durability=DurabilityPolicy.TRANSIENT_LOCAL  # 래치(rviz Map 기본 QoS와 일치)
        self.pub=self.create_publisher(OccupancyGrid,'/map',q)
        self.create_timer(1.0,self.tick); self.tick()
    def tick(self):
        m=OccupancyGrid(); m.header.frame_id='map'; m.header.stamp=self.get_clock().now().to_msg()
        m.info.resolution=self.res; m.info.width=self.w; m.info.height=self.h
        pose=Pose(); pose.position.x=float(self.ox); pose.position.y=float(self.oy); pose.orientation.w=1.0
        m.info.origin=pose; m.data=self.data.tolist()
        self.pub.publish(m)

def main():
    rclpy.init(); n=Map2D()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: rclpy.shutdown()
if __name__=="__main__": main()
