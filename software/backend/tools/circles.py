import struct, math, random, sys
import os
M=os.environ.get('MESH_DIR','/home/pi/cobot-api/static/models/meshes/')
def load(name):
    d=open(M+name+'.stl','rb').read(); n=struct.unpack('<I',d[80:84])[0]; tris=[]
    for i in range(n):
        v=struct.unpack('<12f',d[84+i*50:84+i*50+48]); tris.append((v[0:3],[v[3:6],v[6:9],v[9:12]]))
    return tris
def circ3(p,q,r):
    ax,ay=p; bx,by=q; cx,cy=r
    d=2*(ax*(by-cy)+bx*(cy-ay)+cx*(ay-by))
    if abs(d)<1e-9: return None
    ux=((ax*ax+ay*ay)*(by-cy)+(bx*bx+by*by)*(cy-ay)+(cx*cx+cy*cy)*(ay-by))/d
    uy=((ax*ax+ay*ay)*(cx-bx)+(bx*bx+by*by)*(ax-cx)+(cx*cx+cy*cy)*(bx-ax))/d
    return ux,uy,math.hypot(ax-ux,ay-uy)
def find(name, axis, rmin=20, rmax=70, top=6, tol=0.4):
    tris=load(name); ai={'x':0,'y':1,'z':2}[axis]; o=[i for i in range(3) if i!=ai]
    pts=set()
    for n,vs in tris:
        if abs(n[ai])<0.05:
            for v in vs: pts.add((round(v[o[0]],2),round(v[o[1]],2)))
    pts=list(pts); random.seed(1); found=[]
    for _ in range(6000):
        c=circ3(*random.sample(pts,3))
        if not c or not(rmin<=c[2]<=rmax): continue
        cnt=sum(1 for p in pts if abs(math.hypot(p[0]-c[0],p[1]-c[1])-c[2])<tol)
        found.append((cnt,c))
    found.sort(reverse=True); out=[]
    for cnt,c in found:
        if all(math.hypot(c[0]-e[1][0],c[1]-e[1][1])>3 or abs(c[2]-e[1][2])>3 for e in out):
            out.append((cnt,c))
        if len(out)>=top: break
    return out,len(pts)
if __name__=='__main__':
    name,axis=sys.argv[1],sys.argv[2]
    out,n=find(name,axis)
    print(name,axis,'pts',n)
    for cnt,c in out: print('  inliers',cnt,'centro (%.1f, %.1f) r=%.1f'%c)
