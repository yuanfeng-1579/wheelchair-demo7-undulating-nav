"""Frozen candidate selection; exploratory cells never enter formal denominators."""
from collections import defaultdict

def key(c):return (c['kind'],c['height_m'],c['depth_m'],c['size_m'],c['distance'],c['lines'],c['sigma'])
def choose_confirmations(cells,count=50,seed_base=510000):
 paired=defaultdict(dict)
 for c in cells:
  if c['lines']==128 and c['sigma']==.01:paired[key(c)][c['mode']]=c
 eligible=[]
 for k,modes in paired.items():
  if set(modes)!=set(['single','three']):continue
  good=True
  for c in modes.values():
   error=c['height'] if c['kind']=='stone' else c['depth'];limits=(.015,.025) if c['kind']=='stone' else (.02,.03)
   good&=c['n']>=3 and (c['confirmed_recall'] or 0)>=.9 and (c['precision'] or 0)>=.9 and c['data_valid'] and error['mae'] is not None and error['mae']<=limits[0] and error['p90']<=limits[1]
  if good:eligible.append(modes['single'])
 selected={}
 def add(c,purpose):
  k=key(c)
  if k not in selected:selected[k]={q:c[q] for q in ['kind','height_m','depth_m','size_m','distance','lines','sigma']};selected[k]['purposes']=[]
  selected[k]['purposes'].append(purpose)
 for kind in ['stone','pit']:
  near=sorted([c for c in eligible if c['kind']==kind and c['distance']==1.],key=lambda c:(c['height_m'] if kind=='stone' else c['depth_m'],c['size_m']))
  for c in near[:2]:add(c,'smallest_at_1m')
  far=[c for c in eligible if c['kind']==kind and (c['height_m'] if kind=='stone' else c['depth_m'])==.05 and c['size_m']==(.1 if kind=='stone' else .3)]
  if far:add(max(far,key=lambda c:c['distance']),'farthest_default_target')
 cells=list(selected.values());cases=[]
 for j,c in enumerate(cells):
  kind=c['kind'];dimensions={('height' if kind=='stone' else 'depth'):c['height_m'] if kind=='stone' else c['depth_m'],'length':c['size_m'],'width':c['size_m']}
  for i in range(count):cases.append(dict(id=f'confirm_{j:02d}_{kind}_{i:03d}',cohort='confirmation',group=f'confirm_{j:02d}',kind=kind,distance=c['distance'],shape=('box' if i%2==0 else 'irregular') if kind=='stone' else ('rectangle' if i%2==0 else 'bowl'),dimensions=dimensions,seed=seed_base+len(cases),lines=128,sigma=.01,purposes=c['purposes']))
 return dict(rule='Both modes pass exploratory sample gates, select two smallest at 1m and farthest default target per kind. Deduplicate identical cells. Fresh 50 independently generated scenes per selected cell; no parameter changes.',selected_cells=cells,cases=cases)
