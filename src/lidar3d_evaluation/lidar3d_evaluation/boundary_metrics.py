"""Independent-scene aggregation. Small exploratory samples never certify a boundary."""
from collections import defaultdict
import numpy as np
from .object_metrics import wilson
GROUPS=['stone10','stone15','pit10','pit15','occluded','flat']
def ratio(a,b):return a/b if b else None
def error_stats(values):
 values=[v for v in values if v is not None]
 return dict(n=len(values),mae=float(np.mean(values)) if values else None,p90=float(np.percentile(values,90)) if values else None)
def stats(rr):
 n=len(rr);truth=sum(r['truth_count'] for r in rr);tp=sum(r['target_tp'] for r in rr);risk=sum(r['risk_tp'] for r in rr);fp=sum(r['fp'] for r in rr);pred=sum(r['predictions'] for r in rr);expected_tp=sum(r['tp'] for r in rr)
 aa=[r for r in rr if r['category']=='A'];bb=[r for r in rr if r['category']=='B']
 return dict(n=n,truth_count=truth,confirmed_tp=tp,risk_tp=risk,fp=fp,fn=truth-tp,confirmed_recall=ratio(tp,truth),confirmed_wilson95=wilson(tp,truth),risk_recall=ratio(risk,truth),risk_wilson95=wilson(risk,truth),precision=ratio(expected_tp,pred),precision_wilson95=wilson(expected_tp,pred),
  false_positive_scenes=sum(r['fp']>0 for r in rr),false_positive_fraction=ratio(sum(r['fp']>0 for r in rr),n),false_positive_wilson95=wilson(sum(r['fp']>0 for r in rr),n),
  a_n=len(aa),a_recall=ratio(sum(r['target_tp'] for r in aa),len(aa)),a_wilson95=wilson(sum(r['target_tp'] for r in aa),len(aa)),b_n=len(bb),b_risk_recall=ratio(sum(r['risk_tp'] for r in bb),len(bb)),b_wilson95=wilson(sum(r['risk_tp'] for r in bb),len(bb)),c_n=sum(r['category']=='C' for r in rr),
  height=error_stats([r['height_error'] for r in rr]),depth=error_stats([r['depth_error'] for r in rr]),data_valid=all(r['data_valid'] for r in rr),c_unfounded_free=sum(r['c_unfounded_free'] for r in rr))
def summarize(rows,cohort='core'):
 core=[r for r in rows if r['cohort']==cohort];result=dict(modes={})
 for mode in ['single','three']:
  rr=[r for r in core if r['mode']==mode];groups={g:stats([r for r in rr if r['group']==g]) for g in GROUPS};overall=stats(rr)
  stone_tp=sum(r['tp'] for r in rr if r['kind']=='stone');pit_tp=sum(r['tp'] for r in rr if r['kind'] in ['pit','occluded'])
  ps=ratio(stone_tp,sum(r['stone_predictions'] for r in rr));pp=ratio(pit_tp,sum(r['pit_predictions'] for r in rr));h=overall['height'];d=overall['depth']
  gates=dict(independent_samples=all(g['n']>=50 for g in groups.values()),complete_geometry=bool(rr) and overall['data_valid'],
   stone_recall=all((groups[g]['confirmed_recall'] or 0)>=.9 for g in ['stone10','stone15']),pit_all_recall=all((groups[g]['confirmed_recall'] or 0)>=.9 for g in ['pit10','pit15']),pit_observable_recall=all((groups[g]['a_recall'] or 0)>=.9 for g in ['pit10','pit15']),
   occluded_full_group_risk=(groups['occluded']['risk_recall'] or 0)>=.85,stone_precision=(ps or 0)>=.9,pit_risk_precision=(pp or 0)>=.9,precision=(overall['precision'] or 0)>=.9,
   empty_false_positive=groups['flat']['n']>=50 and groups['flat']['false_positive_fraction']<=.05,
   height_mae=h['mae'] is not None and h['mae']<=.015,height_p90=h['p90'] is not None and h['p90']<=.025,depth_mae=d['mae'] is not None and d['mae']<=.02,depth_p90=d['p90'] is not None and d['p90']<=.03,
   dimensions_not_suppressed=h['n']>=.9*sum(groups[g]['truth_count'] for g in ['stone10','stone15']) and d['n']>=.9*sum(groups[g]['a_n'] for g in ['pit10','pit15']),
   b_depth_invalid=all(not r['depth_valid'] for r in rr if r['category']=='B'),c_not_unfounded_free=overall['c_unfounded_free']==0,window=all(r['frames_used']<=3 and r['window_sec']<=.3 for r in rr))
  result['modes'][mode]=dict(groups=groups,overall=overall,stone_precision=ps,pit_risk_precision=pp,gates=gates,quality_pass=all(gates.values()))
 result['quality_pass']=all(m['quality_pass'] for m in result['modes'].values());return result

def cell_key(r):return (r['mode'],r['kind'],r['height_m'],r['depth_m'],r['size_m'],r['distance'],r['lines'],r['sigma'],r.get('road_profile','strict_flat' if r.get('cohort')=='strict_core' else 'registered_variation'))
def cell_summaries(rows):
 grouped=defaultdict(list)
 for r in rows:
  if r['kind'] in ['stone','pit']:grouped[cell_key(r)].append(r)
 out=[]
 for key,rr in grouped.items():out.append(dict(zip(['mode','kind','height_m','depth_m','size_m','distance','lines','sigma','road_profile'],key),**stats(rr)))
 return out

def reliable_cells(rows):
 out=[];eligible=[r for r in rows if r['cohort'] in ['core','confirmation','strict_core']]
 bad={cell_key(r) for r in eligible if (r['category']=='B' and r['depth_valid']) or r['c_unfounded_free']>0 or r.get('c_audit_unfounded_free',0)>0}
 for c in cell_summaries(eligible):
  e=c['height'] if c['kind']=='stone' else c['depth'];mae_limit=.015 if c['kind']=='stone' else .02;p90_limit=.025 if c['kind']=='stone' else .03
  if cell_key(c) not in bad and c['n']>=50 and (c['confirmed_recall'] or 0)>=.9 and (c['precision'] or 0)>=.9 and c['data_valid'] and e['n']>=.9*c['truth_count'] and e['mae'] is not None and e['mae']<=mae_limit and e['p90']<=p90_limit:out.append(c)
 return out
