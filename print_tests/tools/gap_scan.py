"""서포트가 좁은 틈에 끼는 곳 찾기(소유자 11-30 「쓸데없는 틈이 많음, 서포터가 자꾸 사이에 들어감」).

출력 방향 그대로인 STL(z 위)에서 아래를 보는 면(법선 z < -0.6, 판 위)마다 점을 뿌리고 아래로 광선을 쏴 첫 고체까지
거리 d 를 잰다. d <= 6 mm 면 서포트가 그 틈에 낀다. 판(z=0)까지 닿으면 보통 서포트라 뺀다.
「평평한 틈」(법선 z < -0.97) = 판과 판 사이 · 덧판 아래 같은 틈, 나머지 = 가로 구멍 둥근 천장(눈물방울로 풀 것).

사용: uv run -q --python 3.12 --with trimesh --with shapely --with rtree --with networkx --with scipy \
        python print_tests/tools/gap_scan.py <폴더(하위 폴더의 *.stl)> <결과.json>
"""
import sys, glob, os, json, numpy as np, trimesh
NZ=-0.6; DMAX=6.0; STEP=0.7
out={}
for f in sorted(glob.glob(sys.argv[1]+'/*/*.stl')):
    m=trimesh.load(f); n=m.face_normals; c=m.triangles_center
    sel=np.where((n[:,2]<NZ)&(c[:,2]>0.35))[0]
    if len(sel)==0: out[os.path.basename(f)]=dict(area=0,pts=[]); continue
    areas=m.area_faces[sel]
    k=np.maximum(1,np.round(areas/(STEP**2)).astype(int)); k=np.minimum(k,200)
    pts=[];fa=[];nzl=[]
    tri=m.triangles[sel]
    rng=np.random.default_rng(0)
    NZS=n[sel,2]
    for t,kk,a,z in zip(tri,k,areas,NZS):
        nzl+=[z]*kk
        r=rng.random((kk,2)); m2=r.sum(1)>1; r[m2]=1-r[m2]
        p=t[0]+r[:,0:1]*(t[1]-t[0])+r[:,1:2]*(t[2]-t[0]); pts.append(p); fa+= [a/kk]*kk
    P=np.vstack(pts); A=np.array(fa); NZ_=np.array(nzl)
    ori=P-np.array([0,0,0.02]); dirs=np.tile([0,0,-1.0],(len(P),1))
    loc,idx,_=m.ray.intersects_location(ori,dirs,multiple_hits=False)
    d=np.full(len(P),np.inf)
    if len(idx): d[idx]=ori[idx,2]-np.asarray(loc).reshape(-1,3)[:,2]
    gap=np.isfinite(d)&(d<=DMAX)
    out[os.path.basename(f)]=dict(area=float(A[gap].sum()),n=int(gap.sum()),
        dmin=float(d[gap].min()) if gap.any() else None,
        thin=float(A[gap&(d<=2.0)].sum()), flat=float(A[gap&(NZ_<-0.97)].sum()), flat_pts=P[gap&(NZ_<-0.97)].round(1).tolist()[:3000], flat_d=d[gap&(NZ_<-0.97)].round(2).tolist()[:3000],
        pts=P[gap].round(1).tolist()[:4000], d=d[gap].round(2).tolist()[:4000])
    o=out[os.path.basename(f)]; print(f"{os.path.basename(f):32s} 전체 {o['area']:7.1f}  평평한 틈 {o['flat']:7.1f} mm²", flush=True)
json.dump(out,open(sys.argv[2],'w'))
