"""Observed negative geometry and conservative beam-gap evidence; no scene labels."""
import numpy as np

def empty_grid(c):
    r=c['ground_grid'];x=c.get('grid_x_min',c['x_min'])
    w=int(np.ceil((c['x_max']-x)/r));h=int(np.ceil(2*c['y_max']/r))
    return dict(resolution=r,width=w,height=h,origin=[x,-c['y_max'],0.],data=[-1]*(w*h))

def mark(grid,xy,value):
    if not len(xy):return
    ij=np.floor((np.asarray(xy)[:,:2]-grid['origin'][:2])/grid['resolution']).astype(int)
    ok=(ij[:,0]>=0)&(ij[:,0]<grid['width'])&(ij[:,1]>=0)&(ij[:,1]<grid['height'])
    a=np.asarray(grid['data']);a[ij[ok,1]*grid['width']+ij[ok,0]]=value;grid['data']=a.tolist()

def detection(points,residual,reference,measured):
    lo,hi=np.percentile(points[:,:2],[2,98],axis=0);size=hi-lo
    # A narrow wall is risk evidence, with a finite observed footprint only.
    size=np.maximum(size,.025);center=(lo+hi)/2;lo=center-size/2;hi=center+size/2
    z=float(np.median(reference));depth=float(np.percentile(-residual,95)) if measured else 0.
    return dict(classification=2 if measured else 3,center=[*center.tolist(),z-depth/2],size=[*size.tolist(),max(depth,.025)],
        observed_height=0.,height_valid=False,observed_depth=depth,depth_valid=bool(measured),effective_points=len(points),
        observed_area=float(np.prod(size)),boundary=[[lo[0],lo[1],z],[hi[0],lo[1],z],[hi[0],hi[1],z],[lo[0],hi[1],z]],
        confidence=float(min(1,len(points)/30)*(.85 if measured else .5)))

def negative_regions(p,residual,reference,roi,c,components,grid):
    # Coherent cell medians suppress isolated Gaussian tails before clustering.
    ids=np.flatnonzero(roi);selected=[]
    if not len(ids):return []
    from .geometry import xy_groups
    _, inv, counts = xy_groups(np.floor(p[ids, :2]/.04).astype(np.int32))
    below = residual[ids] < -.008
    enough = np.bincount(inv, weights=below, minlength=len(counts)) >= .65 * counts
    candidates = np.flatnonzero((counts >= 3) & enough)
    if not len(candidates):
        return []
    order = np.argsort(inv)
    end = np.cumsum(counts)
    for i in candidates:
        group = ids[order[end[i]-counts[i]:end[i]]]
        r = residual[group]
        if np.median(r) < -.012:
            selected.extend(group[r < -.008])
    if not selected:return []
    ids=np.array(selected);out=[]
    for indices in components(p[ids],c):
        chosen=ids[indices]
        if len(chosen)<6:continue
        points=p[chosen];span=np.ptp(points[:,:2],axis=0)
        if span.max()<.06:continue
        # Bottom support requires a two-dimensional, near-road-parallel surface.
        deep=chosen[residual[chosen]<-.025]
        measured=False
        deep_span=np.ptp(p[deep,:2],axis=0) if len(deep) else np.zeros(2)
        # Shallow wall/edge returns cannot supply area for a measured bottom.
        if len(deep)>=10 and deep_span[0]>=.07 and deep_span[1]>=.04:
            bottom=p[deep];a=np.column_stack((bottom[:,:2],np.ones(len(bottom))))
            coef=np.linalg.lstsq(a,bottom[:,2],rcond=None)[0]
            measured=np.linalg.norm(coef[:2])<.35 and np.percentile(np.abs(bottom[:,2]-a@coef),90)<.02
        d=detection(points,residual[chosen],reference[chosen],measured);out.append(d);mark(grid,points[:,:2],100)
    return out

def scan_edges(xyz,lattice,coef,c,grid):
    if lattice is None:return []
    shape=tuple(lattice['shape']);dirs=np.asarray(lattice['directions'],float).reshape(*shape,3);p=xyz.reshape(*shape,3)
    origin=np.asarray(lattice['origin'],float);den=dirs[:,:,2]-dirs[:,:,:2]@coef[:2]
    with np.errstate(divide='ignore',invalid='ignore'):t=(coef[:2]@origin[:2]+coef[2]-origin[2])/den
    expected=origin+dirs*t[:,:,None];finite=np.isfinite(p).all(axis=2)
    residual=p[:,:,2]-p[:,:,:2]@coef[:2]-coef[2];ground=finite&(np.abs(residual)<.018)
    evidence=np.zeros(shape,bool)
    # Missing intervals are evidence only when bracketed by actual road returns.
    for h in range(shape[1]):
        missing=~finite[:,h];start=np.flatnonzero(missing&~np.r_[False,missing[:-1]])
        end=np.flatnonzero(missing&~np.r_[missing[1:],False])
        for a,b in zip(start,end):
            if a>0 and b+1<shape[0] and ground[a-1,h] and ground[b+1,h] and b-a+1>=2:
                evidence[a:b+1,h]=True
    # Measured spacing jump must also have actual below-reference evidence.
    spacing=np.linalg.norm(np.diff(p,axis=0),axis=2);normal=np.linalg.norm(np.diff(expected,axis=0),axis=2)
    jumps=(spacing>normal+.02)&(spacing>normal*1.5)&finite[:-1]&finite[1:]
    evidence[:-1]|=jumps&(residual[:-1]<-.008);evidence[1:]|=jumps&(residual[1:]<-.008)
    # Support in at least three adjacent horizontal beams at the same region.
    coherent=evidence.copy();coherent[:,1:-1]&=evidence[:,:-2]&evidence[:,2:];coherent[:,0]=False;coherent[:,-1]=False
    mask=coherent&(t>0)&(expected[:,:,0]>=c['x_min'])&(expected[:,:,0]<=c['x_max'])&(np.abs(expected[:,:,1])<=c['y_max'])
    points=expected[mask]
    if len(points)<6:return []
    from .geometry import _components
    out=[]
    for idx in _components(points,c):
        q=points[idx]
        if len(q)<6 or np.ptp(q[:,1])<.02:continue
        d=detection(q,np.zeros(len(q)),q[:,2],False);out.append(d);mark(grid,q[:,:2],100)
    return out

def merge_regions(regions):
    """Associate nearby longitudinal pit edges; never join two measured bottoms."""
    out=[]
    for d in sorted(regions,key=lambda v:not v['depth_valid']):
        joined=False
        for existing in out:
            if existing['depth_valid'] and d['depth_valid']:continue
            a,b=np.array(existing['center'][:2]),np.array(d['center'][:2]);sa,sb=np.array(existing['size'][:2]),np.array(d['size'][:2])
            gap=np.abs(a-b)-(sa+sb)/2
            if gap[0]>.16 or gap[1]>.04:continue
            lo=np.minimum(a-sa/2,b-sb/2);hi=np.maximum(a+sa/2,b+sb/2);z=existing['center'][2]
            existing['center'][:2]=((lo+hi)/2).tolist();existing['size'][:2]=(hi-lo).tolist();existing['observed_area']=float(np.prod(hi-lo))
            existing['boundary']=[[lo[0],lo[1],z],[hi[0],lo[1],z],[hi[0],hi[1],z],[lo[0],hi[1],z]]
            existing['effective_points']+=d['effective_points'];joined=True;break
        if not joined:out.append(d.copy())
    return out
