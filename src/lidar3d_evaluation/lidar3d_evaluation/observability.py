"""Offline visibility from mesh/rays; no detection outputs are accepted here."""
import numpy as np
from .mesh_metrics import raycast_meshes

def categorize(visible_fraction,bottom_returns,wall_returns,wall_horizontal_beams):
    if visible_fraction>=.3 and bottom_returns>=10:return 'A'
    if wall_returns>=6 and wall_horizontal_beams>=3:return 'B'
    return 'C'

def analyze(trial,raw):
    az,el=raw['azimuth'],raw['elevation'];d=np.column_stack((np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)))
    origin=np.array([0.,0.,.6]);expected,labels=raycast_meshes(d,origin,trial['meshes']);valid=raw['return_state']==0
    mask=valid&np.isfinite(expected);noise=float(np.std(raw['ranges'][mask]-expected[mask])) if mask.any() else None
    result=dict(geometry_agreement=float(np.mean(valid==np.isfinite(expected))),noise_std_m=noise)
    if not trial['truth']:return result
    target=trial['truth'][0];center=np.array(target['center']);size=np.array(target['size']);lo=center[:2]-size[:2]/2;hi=center[:2]+size[:2]/2
    point=origin+d*np.where(np.isfinite(expected),expected,0)[:,None];a,b,c=trial['road_plane'];residual=point[:,2]-a*point[:,0]-b*point[:,1]-c
    inside=np.all((point[:,:2]>=lo-1e-6)&(point[:,:2]<=hi+1e-6),axis=1)&mask
    bottom=inside&(np.abs(residual+target['depth'])<1e-5);wall=inside&(residual<-.008)&~bottom
    n=32;x,y=np.meshgrid(lo[0]+(np.arange(n)+.5)*size[0]/n,lo[1]+(np.arange(n)+.5)*size[1]/n)
    xy=np.column_stack((x.ravel(),y.ravel()))
    if target['shape']=='bowl':xy=xy[np.sum(((xy-center[:2])/(size[:2]/2))**2,axis=1)<=.25]
    z=xy@np.array([a,b])+c-target['depth'];sample=np.column_stack((xy,z));vectors=sample-origin;length=np.linalg.norm(vectors,axis=1)
    hits,_=raycast_meshes(vectors/length[:,None],origin,trial['meshes']);visible=np.abs(hits-length)<.0005;fraction=float(visible.mean())
    beams=len(np.unique(raw['horizontal_index'][wall]));floor_count=int(bottom.sum());wall_count=int(wall.sum())
    # Coverage uses distinct floor cells, relative to all bottom samples at ~1cm resolution.
    actual=origin+d*np.where(mask,raw['ranges'],0)[:,None]
    cells=np.unique(np.floor((actual[bottom,:2]-lo)/.01).astype(int),axis=0)
    floor_area=size[0]*size[1]*(np.pi/16 if target['shape']=='bowl' else 1.)
    result.update(category=categorize(fraction,floor_count,wall_count,beams),bottom_visible_fraction=fraction,
        theoretical_occlusion_fraction=1-fraction,bottom_returns=floor_count,wall_returns=wall_count,wall_horizontal_beams=beams,
        effective_bottom_coverage=min(1,len(cells)*.0001/floor_area),note='Bottom visibility sampled independently at 32x32; B wall evidence independent of detections. No detection-dependent classification.')
    return result
