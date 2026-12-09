"""Official ground labels replace road-fit candidates only; no truth input."""
import sys,time
from pathlib import Path
import numpy as np
from .geometry import detect_points,default_config

def detect_patchwork(points,config=None,lattice=None):
 w=Path(__file__).resolve().parents[3];sys.path.insert(0,str(w/'build/patchwork_native'))
 import lidar3d_patchwork_native as native
 c=default_config();c.update(config or {});p=np.asarray(points,float)
 mask=np.isfinite(p).all(axis=1)&(p[:,0]>=c['fit_x_min'])&(p[:,0]<=c['x_max'])&(np.abs(p[:,1])<=c['fit_y_max']);ids=np.flatnonzero(mask);start=time.perf_counter()
 segmentation=native.segment(np.asarray(p[ids]-[0,0,.6],np.float32));ground_ids=ids[np.asarray(segmentation['ground_indices'],int)]
 ms=(time.perf_counter()-start)*1000
 result=detect_points(p,c,lattice=lattice,ground_candidates=p[ground_ids])
 result['processing_ms']+=ms
 result['ground_segmentation']=dict(backend='patchworkpp',upstream_commit=native.upstream_commit,input_indices=ids.tolist(),ground_indices=ground_ids.tolist(),ground_count=len(ground_ids),input_count=len(ids),segmentation_ms=ms,native_time_us=float(segmentation['native_time_us']),sensor_height=.6,min_range=.1,max_range=5.5,enable_RNR=False,note='Fresh instance. All points retained by common obstacle detector; labels only select road-fit candidates.')
 return result
