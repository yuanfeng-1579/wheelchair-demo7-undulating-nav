"""Additional offline evidence, never a detector input or a denominator filter."""
import math
from .object_metrics import match_objects

def dimensions(predictions,truth,category):
 result=dict(length_abs_error_m=None,width_abs_error_m=None,area_abs_error_m2=None,area_ratio=None,effective_points=None,observed_bbox_iou=None,observed_bbox_center_error_m=None)
 expected=[dict(t,classification=3 if category=='B' else t['classification']) for t in truth]
 matches=match_objects(predictions,expected)['matches']
 if not matches:return result
 m=matches[0];p,t=predictions[m['prediction']],truth[m['truth']];a,b=math.prod(p['size'][:2]),math.prod(t['size'][:2])
 return dict(length_abs_error_m=abs(p['size'][0]-t['size'][0]),width_abs_error_m=abs(p['size'][1]-t['size'][1]),area_abs_error_m2=abs(a-b),area_ratio=a/b,effective_points=p['effective_points'],observed_bbox_iou=m['iou'],observed_bbox_center_error_m=m['center_error_m'])

def failure_reason(r):
 if not r['data_valid']:return 'INVALID_CAPTURE_OR_GEOMETRY'
 if not r['reference']:return 'UNRELIABLE_ROAD_REFERENCE'
 if r['category']=='C':
  if r.get('c_unfounded_free',0) or r.get('c_audit_unfounded_free',0):return 'C_UNFOUNDED_FREE'
  return 'C_OUTSIDE_OUTPUT_GRID_UNASSESSED' if r.get('c_audit_covered') is False else 'C_UNOBSERVABLE_RETAINED_FN'
 if r['category']=='B' and r.get('depth_valid'):return 'B_INVALID_DEPTH_CLAIM'
 if r['category']=='B' and r['risk_tp']:return 'B_RISK_ONLY_DEPTH_UNAVAILABLE'+('_EXTRA_FP' if r['fp'] else '')
 if r['category']=='A' and r['risk_tp'] and not r['target_tp'] and not r.get('depth_valid'):return 'A_RISK_ONLY_NO_VALID_DEPTH'
 if r['truth_count'] and not r['target_tp']:
  if r['distance']>=5.:return 'ROI_TRUNCATION_5M'
  if r.get('target_returns') is not None and r['target_returns']<6:return 'SPARSE_TARGET_RETURNS'
  if r['kind']=='stone' and r.get('height_m',1)<.03:return 'BELOW_CONFIGURED_HEIGHT_GATE'
  return 'GEOMETRY_CLUSTER_OR_MATCH_FAILURE'
 if r['fp']:return 'UNMATCHED_PREDICTION_FP'
 return 'MATCHED' if r['truth_count'] else 'EMPTY_CORRECT'

def assert_independent_rows(rows):
 """One physical scene per backend/mode/condition; replays do not add trials."""
 fields=['backend','mode','kind','seed','shape','distance','height_m','depth_m','size_m','lines','sigma'];seen=set()
 for r in rows:
  key=tuple(r[k] for k in fields)
  if key in seen:raise ValueError('duplicate physical scene/replay cannot increase independent N: '+str(key))
  seen.add(key)

def pair_comparison(rows):
 if not any(r['backend']=='patchworkpp' for r in rows):return []
 groups={}
 for r in rows:groups.setdefault((r['input_manifest_sha256'],r['id'],r['mode']),{})[r['backend']]=r
 out=[]
 for key,group in groups.items():
  if set(group)!=set(['baseline','patchworkpp']):raise ValueError('unpaired backend case: '+str(key))
  a,b=group['baseline'],group['patchworkpp'];ah,bh=a.get('raw_scan_sha256'),b.get('raw_scan_sha256')
  if ah and bh and ah!=bh:raise ValueError('backend comparison uses different measured bytes')
  r=dict(input_manifest_sha256=key[0],id=key[1],mode=key[2],cohort=a['cohort'],kind=a['kind'],raw_scan_sha256=ah or bh,status='COMPLETE' if ah and bh and a['data_valid'] and b['data_valid'] else 'INCOMPLETE')
  for field in ['tp','target_tp','risk_tp','fp','processing_ms','height_error','depth_error']:
   r['baseline_'+field]=a.get(field);r['patchworkpp_'+field]=b.get(field)
  for field in ['tp','target_tp','risk_tp','fp']:r[field+'_delta']=b[field]-a[field]
  r['processing_delta_ms']=b['processing_ms']-a['processing_ms'] if a['processing_ms'] is not None and b['processing_ms'] is not None else None;out.append(r)
 return out

def audit_unknown(grid,target,actual_road_xy):
 """Offline cell-centre hazard mask; zero evaluated cells is NOT a safe PASS."""
 import numpy as np
 res=grid['resolution'];xx,yy=np.meshgrid(grid['origin'][0]+(np.arange(grid['width'])+.5)*res,grid['origin'][1]+(np.arange(grid['height'])+.5)*res);c=target['center'];s=target['size']
 inside=(np.abs(xx-c[0])<s[0]/2+1e-9)&(np.abs(yy-c[1])<s[1]/2+1e-9)
 if target['shape']=='bowl':inside&=((xx-c[0])/(s[0]/2))**2+((yy-c[1])/(s[1]/2))**2<1.+1e-9
 support=np.zeros_like(inside);xy=np.asarray(actual_road_xy,float).reshape(-1,2)
 for i,j in np.floor((xy-np.asarray(grid['origin'][:2]))/res).astype(int):
  if 0<=i<grid['width'] and 0<=j<grid['height']:support[j,i]=True
 data=np.asarray(grid['data']).reshape(inside.shape);n=int(inside.sum())
 return dict(c_audit_cells=n,c_audit_covered=n>0,c_audit_road_supported_cells=int(np.sum(inside&support)),c_audit_unfounded_free=int(np.sum(inside&~support&(data==0))),c_audit_unknown_fraction=float(np.mean(data[inside]==-1)) if n else None)
