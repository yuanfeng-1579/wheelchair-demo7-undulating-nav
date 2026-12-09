"""Single-frame local-road residual geometry, independent of ROS and simulation truth."""
import time
import numpy as np
from scipy.spatial import cKDTree

def default_config():
    return dict(fit_x_min=.45,x_min=.6,x_max=5.,fit_y_max=1.,y_max=.8,ground_grid=.05,
        local_step=.2,local_radius=.4,plane_threshold=.015,seed_band=.02,
        max_slope=.27,min_ground_cells=30,min_inlier_fraction=.55,local_min_cells=8,
        positive_threshold=.025,min_height=.03,min_cluster_points=6,voxel=.025,cluster_radius=.065,
        ransac_iterations=100,min_horizontal_extent=.035,enable_negative=False)

def transform_points(xyz,translation,quaternion):
    q=np.asarray(quaternion,float);norm=np.linalg.norm(q)
    if not np.isfinite(q).all() or norm<1e-12:raise ValueError('invalid transform quaternion')
    x,y,z,w=q/norm
    rot=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    return np.asarray(xyz,float)@rot.T+np.asarray(translation,float)

def _robust_fit(points,threshold):
    a=np.column_stack((points[:,:2],np.ones(len(points))));mask=np.ones(len(points),bool)
    for _ in range(4):
        if mask.sum()<4:return None,None
        coef=np.linalg.lstsq(a[mask],points[mask,2],rcond=None)[0]
        next_mask = np.abs(points[:,2]-a@coef) < threshold
        if np.array_equal(next_mask, mask):
            return coef,mask
        mask = next_mask
    if mask.sum()<4:return None,None
    return coef,mask

def _seed(points,c):
    a=np.column_stack((points[:,:2],np.ones(len(points))));rng=np.random.default_rng(7341)
    best=np.zeros(len(points),bool)
    for _ in range(c['ransac_iterations']):
        ids=rng.choice(len(points),3,replace=False);mat=a[ids]
        if abs(np.linalg.det(mat))<1e-8:continue
        coef=np.linalg.solve(mat,points[ids,2])
        if np.linalg.norm(coef[:2])>c['max_slope']:continue
        mask=np.abs(points[:,2]-a@coef)<c['plane_threshold']
        if mask.sum()>best.sum():best=mask
    if best.sum()<c['min_ground_cells'] or best.mean()<c['min_inlier_fraction']:return None,None
    return _robust_fit(points[best],c['plane_threshold'])[0],best

def _plane(coef,points,center,extent,global_plane=False):
    residual=points[:,2]-points[:,:2]@coef[:2]-coef[2]
    rmse=float(np.sqrt(np.mean(residual**2)));normal=np.array([-coef[0],-coef[1],1.]);normal/=np.linalg.norm(normal)
    return dict(a=float(coef[0]),b=float(coef[1]),c=float(coef[2]),normal=normal.tolist(),
        center=list(center)+[float(np.dot(center,coef[:2])+coef[2])],extent=extent,
        fitted_points=len(points),rmse=rmse,reliability=float(np.clip(1-rmse/.03,0,1)),valid=True,global_plane=global_plane)

def _components(points,c):
    vox,inverse=np.unique(np.floor(points/c['voxel']).astype(np.int32),axis=0,return_inverse=True)
    centers=(vox+.5)*c['voxel'];parent=np.arange(len(vox))
    def root(i):
        while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
        return i
    for i,j in cKDTree(centers).query_pairs(c['cluster_radius']):
        a,b=root(i),root(j)
        if a!=b:parent[b]=a
    groups=np.array([root(i) for i in range(len(vox))])[inverse]
    return [np.flatnonzero(groups==g) for g in np.unique(groups)]

def xy_groups(cells):
    """Lexicographic cell order via scalar keys for signed int32 coordinates."""
    packed = cells[:, 0].astype(np.int64) * (1 << 32) + cells[:, 1]
    _, first, inverse, counts = np.unique(packed, return_index=True, return_inverse=True, return_counts=True)
    return cells[first], inverse, counts


def cell_medians(points, groups, counts, minimum):
    starts = np.cumsum(counts) - counts
    left = (starts + (counts - 1) // 2)[counts >= minimum]
    right = (starts + counts // 2)[counts >= minimum]
    out = np.empty((len(left), points.shape[1]))
    for column, values in enumerate(points.T):
        order = np.lexsort((values, groups))
        out[:, column] = (values[order[left]] + values[order[right]]) / 2
    return out


def detect_points(xyz,config=None,lattice=None,ground_candidates=None):
    start=time.perf_counter();c=default_config();c.update(config or {})
    from .negative import empty_grid,mark,negative_regions,scan_edges,merge_regions
    result=dict(reference_reliable=False,planes=[],detections=[],processing_ms=0.,valid_input_points=0)
    if c['enable_negative']:result['risk_grid']=empty_grid(c)
    def done():result['processing_ms']=(time.perf_counter()-start)*1000;return result
    p=np.asarray(xyz,dtype=float)
    if p.ndim!=2 or p.shape[1]!=3:raise ValueError('XYZ must be an Nx3 array')
    full=p.copy()
    p=p[np.isfinite(p).all(axis=1)];p=p[(p[:,0]>=c['fit_x_min'])&(p[:,0]<=c['x_max'])&(np.abs(p[:,1])<=c['fit_y_max'])]
    result['valid_input_points']=len(p)
    if len(p)<c['min_ground_cells']:return done()
    # Optional external labels select only road-fit inputs; retain all points for detection.
    fit_points=p if ground_candidates is None else np.asarray(ground_candidates,float)
    if fit_points.ndim!=2 or fit_points.shape[1]!=3:raise ValueError('ground candidates must be Nx3')
    fit_points=fit_points[np.isfinite(fit_points).all(axis=1)]
    fit_points=fit_points[(fit_points[:,0]>=c['fit_x_min'])&(fit_points[:,0]<=c['x_max'])&(np.abs(fit_points[:,1])<=c['fit_y_max'])]
    if len(fit_points)<c['min_ground_cells']:return done()
    # Equal weight per 5cm cell prevents dense near returns dominating RANSAC.
    _, inv, counts = xy_groups(np.floor(fit_points[:, :2]/c['ground_grid']).astype(np.int32))
    reps = cell_medians(fit_points, inv, counts, minimum=2)
    if len(reps)<c['min_ground_cells']:return done()
    coef,seed=_seed(reps,c)
    if coef is None:return done()
    ground=reps[np.abs(reps[:,2]-reps[:,:2]@coef[:2]-coef[2])<c['seed_band']]
    if len(ground)<c['min_ground_cells']:return done()
    result['reference_reliable']=True
    result['planes'].append(_plane(coef,ground,[2.,0.],[5.,2.,0.],True))
    tree=cKDTree(ground[:,:2]);bins,inverse,_=xy_groups(np.floor(p[:,:2]/c['local_step']).astype(np.int32))
    coefs=np.zeros((len(bins),3));supported=np.zeros(len(bins),bool)
    for i,cell in enumerate(bins):
        center=(cell+.5)*c['local_step'];ids=tree.query_ball_point(center,c['local_radius'])
        if len(ids)<c['local_min_cells']:continue
        local=ground[ids];fit,mask=_robust_fit(local,c['plane_threshold'])
        if fit is None or np.linalg.norm(fit[:2])>c['max_slope']:continue
        if abs(np.dot(np.r_[center,1],fit-coef))>.035:continue
        coefs[i]=fit;supported[i]=True
        result['planes'].append(_plane(fit,local[mask],center.tolist(),[c['local_step'],c['local_step'],0.]))
    pc=coefs[inverse];reference=np.einsum('ij,ij->i',p[:,:2],pc[:,:2])+pc[:,2]
    residual=p[:,2]-reference
    roi=(p[:,0]>=c['x_min'])&(np.abs(p[:,1])<=c['y_max'])&supported[inverse]
    ids=np.flatnonzero(roi&(residual>=c['positive_threshold']))
    for indices in (_components(p[ids],c) if len(ids) else []):
        chosen=ids[indices]
        if len(chosen)<c['min_cluster_points']:continue
        points=p[chosen];height=float(np.percentile(residual[chosen],95))
        low,high=np.percentile(points[:,:2],[2,98],axis=0);size=high-low
        if height<c['min_height'] or size.max()<c['min_horizontal_extent'] or np.prod(size)<.00015:continue
        center=(low+high)/2;ground_z=float(np.median(reference[chosen]));confidence=float(min(1,len(chosen)/20)*min(1,height/.05)*result['planes'][0]['reliability'])
        boundary=[[float(low[0]),float(low[1]),ground_z],[float(high[0]),float(low[1]),ground_z],
                  [float(high[0]),float(high[1]),ground_z],[float(low[0]),float(high[1]),ground_z]]
        result['detections'].append(dict(classification=1,center=[*center.tolist(),ground_z+height/2],size=[*size.tolist(),height],
            observed_height=height,height_valid=True,observed_depth=0.,depth_valid=False,effective_points=len(chosen),
            observed_area=float(np.prod(size)),boundary=boundary,confidence=confidence))
    if c['enable_negative']:
        from .terrain_evidence import (current_observation, mark_current_road,
                                       verify_current_bottom, veto_detection_footprints)
        grid = result['risk_grid']
        observation = current_observation(lattice, full) if lattice is not None else None
        negatives = negative_regions(p, residual, reference, roi, c, _components, grid)
        if observation is not None:
            negatives.extend(scan_edges(observation[0], lattice, coef, c, grid))
            if c.get('enhanced_edges', False):
                from .edge_warning import coherent_edges
                edges = coherent_edges(observation[0], lattice, coef, c)
                negatives.extend(edges)
                for edge in edges:
                    mark(grid, np.asarray(edge['boundary'])[:, :2], 100)
            veto, near_support = mark_current_road(grid, observation, coef, bins[supported], coefs[supported], c)
        negatives = merge_regions(negatives)
        verify_current_bottom(negatives, observation, coef)
        result['detections'].extend(negatives)
        for d in result['detections']:
            if d['classification']==1:mark(grid,np.array(d['boundary'])[:,:2],100)
        if observation is not None and c.get('record_terrain_veto', False):
            veto_detection_footprints(grid, veto, result['detections'])
            result['terrain_veto'] = veto
            near_values = np.asarray(grid['data']).copy()
            near_values[(near_values == -1) & near_support & ~veto] = 0
            result['nearfield_observation'] = dict(grid, data=near_values.tolist())
    return done()
