#!/usr/bin/env python3
# map.pcd (대용량) → voxel 다운샘플 → 가벼운 viz용 PCD
import numpy as np, struct, sys

src = sys.argv[1] if len(sys.argv)>1 else "/home/und/.jszr/map/map.pcd"
dst = sys.argv[2] if len(sys.argv)>2 else "/opt/zsrobot/map_viz.pcd"
voxel = float(sys.argv[3]) if len(sys.argv)>3 else 0.15

# --- PCD 헤더 파싱 ---
with open(src,'rb') as f:
    header=b""; 
    while b"DATA" not in header.split(b"\n")[-1] if header else True:
        line=f.readline(); header+=line
        if line.startswith(b"DATA"): break
    data_start=f.tell()
    lines=header.decode('ascii',errors='ignore').split('\n')
    meta={}
    for ln in lines:
        p=ln.split()
        if p: meta[p[0]]=p[1:]
    fields=meta['FIELDS']; sizes=list(map(int,meta['SIZE'])); counts=[int(x) for x in meta.get('COUNT',['1']*len(fields))]
    npts=int(meta['POINTS'][0]); dtype_fmt=meta['DATA'][0]
    pstep=sum(s*c for s,c in zip(sizes,counts))
    print(f"  점 {npts}, point_step {pstep}, fields {fields}")
    raw=f.read(npts*pstep)

# x,y,z 오프셋 (float32 가정)
off={}; o=0
for fn,s,c in zip(fields,sizes,counts): off[fn]=o; o+=s*c
arr=np.frombuffer(raw,dtype=np.uint8).reshape(npts,pstep)
def col(name):
    o=off[name]; return arr[:,o:o+4].copy().view(np.float32).reshape(-1)
x,y,z=col('x'),col('y'),col('z')
inten=col('intensity') if 'intensity' in off else np.zeros(npts,np.float32)
m=np.isfinite(x)&np.isfinite(y)&np.isfinite(z)
x,y,z,inten=x[m],y[m],z[m],inten[m]
# voxel 다운샘플
keys=np.floor(np.stack([x,y,z],1)/voxel).astype(np.int64)
_,idx=np.unique(keys,axis=0,return_index=True)
x,y,z,inten=x[idx],y[idx],z[idx],inten[idx]
n=len(x); print(f"  다운샘플 → {n} 점 (voxel {voxel}m)")
# PCD 저장 (binary, x y z intensity)
with open(dst,'wb') as f:
    h=("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
       f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    f.write(h.encode())
    out=np.stack([x,y,z,inten],1).astype(np.float32)
    f.write(out.tobytes())
print(f"  저장: {dst}")
