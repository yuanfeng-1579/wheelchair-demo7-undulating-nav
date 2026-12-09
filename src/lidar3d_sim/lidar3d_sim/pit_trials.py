"""Closed collidable terrain with actual recessed surface; offline geometry labels."""
import numpy as np
from .terrain_trials import _prism

def pit_meshes(plane,distance,lateral,length,width,depth,shape):
    x0,x1=distance,distance+length;y0,y1=lateral-width/2,lateral+width/2
    meshes=[]
    for xa,xb,ya,yb in [(-2,x0,-2,2),(x1,8,-2,2),(x0,x1,-2,y0),(x0,x1,y1,2)]:
        meshes.append(_prism([[xa,ya],[xb,ya],[xb,yb],[xa,yb]],plane,.4,'ground',True))
    if shape=='rectangle':
        # Lowered closed solid exposes its top as floor and four road slab walls.
        lower=[plane[0],plane[1],plane[2]-depth]
        meshes.append(_prism([[x0,y0],[x1,y0],[x1,y1],[x0,y1]],lower,.4-depth,'pit_floor',True))
    elif shape=='bowl':
        # Smooth circular bowl with a central flat bottom; closed at the base.
        n=20;x,y=np.meshgrid(np.linspace(x0,x1,n+1),np.linspace(y0,y1,n+1));xy=np.column_stack((x.ravel(),y.ravel()))
        radius=np.sqrt(((xy[:,0]-(x0+x1)/2)/(length/2))**2+((xy[:,1]-lateral)/(width/2))**2)
        t=np.clip((radius-.5)/.5,0,1);dip=depth*(1-3*t*t+2*t*t*t)
        z=xy@plane[:2]+plane[2];vertices=np.vstack((np.column_stack((xy,z-dip)),np.column_stack((xy,z-.4))));N=len(xy);faces=[]
        for j in range(n):
            for i in range(n):
                a=j*(n+1)+i;b=a+1;d=a+n+1;c=d+1
                faces.extend([[a,b,c],[a,c,d],[N+a,N+c,N+b],[N+a,N+d,N+c]])
        edge=list(range(n+1))+[j*(n+1)+n for j in range(1,n+1)]+[n*(n+1)+i for i in range(n-1,-1,-1)]+[j*(n+1) for j in range(n-1,0,-1)]
        for i,a in enumerate(edge):
            b=edge[(i+1)%len(edge)];faces.extend([[a,N+b,b],[a,N+a,N+b]])
        meshes.append(dict(role='pit_bowl',vertices=vertices.tolist(),faces=faces))
    else:raise ValueError('unknown pit shape')
    center=[(x0+x1)/2,lateral,float(np.dot([(x0+x1)/2,lateral],plane[:2])+plane[2]-depth/2)]
    return meshes,dict(classification=2,center=center,size=[length,width,depth],depth=depth,shape=shape,near_edge_distance=distance)
