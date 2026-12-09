"""Independent offline triangle-ray intersections; never generates sensor input."""
import numpy as np

def raycast_meshes(directions,origin,meshes):
    d=np.asarray(directions,float);o=np.asarray(origin,float);best=np.full(len(d),np.inf);labels=np.full(len(d),-1,int)
    for index,mesh in enumerate(meshes):
        vertices=np.asarray(mesh['vertices'],float)
        # Broad-phase ray/AABB test avoids testing every road ray against tiny pit triangles.
        lo,hi=vertices.min(axis=0)-1e-9,vertices.max(axis=0)+1e-9
        parallel=np.abs(d)<1e-14
        with np.errstate(divide='ignore',invalid='ignore'):
            ta=(lo-o)/d;tb=(hi-o)/d
        near=np.where(parallel,-np.inf,np.minimum(ta,tb));far=np.where(parallel,np.inf,np.maximum(ta,tb))
        eligible=(np.max(near,axis=1)<=np.min(far,axis=1))&(np.min(far,axis=1)>=.1)&~np.any(parallel&((o<lo)|(o>hi)),axis=1)
        ids=np.flatnonzero(eligible);local=d[ids]
        for face in mesh['faces']:
            v0,v1,v2=vertices[face];e1=v1-v0;e2=v2-v0
            h=np.cross(local,e2);det=np.sum(h*e1,axis=1);ok=np.abs(det)>1e-12
            inv=np.divide(1.,det,out=np.zeros(len(local)),where=ok);s=o-v0
            u=np.sum(s*h,axis=1)*inv;q=np.cross(s,e1);v=np.sum(local*q,axis=1)*inv;t=np.dot(e2,q)*inv
            hit=ok&(u>=-1e-10)&(v>=-1e-10)&(u+v<=1+1e-10)&(t>=.1)&(t<15)&(t<best[ids])
            best[ids[hit]]=t[hit];labels[ids[hit]]=index
    return best,labels
