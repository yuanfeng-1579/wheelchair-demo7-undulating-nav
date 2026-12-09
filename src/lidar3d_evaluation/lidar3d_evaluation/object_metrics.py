"""Offline object matching. This module alone consumes target truth."""
import math

def wilson(success,total,z=1.959963984540054):
    if not total:return None,None
    p=success/total;den=1+z*z/total;center=(p+z*z/(2*total))/den
    radius=z*math.sqrt(p*(1-p)/total+z*z/(4*total*total))/den
    return center-radius,center+radius

def bbox_iou(a,b):
    alo=[a['center'][i]-a['size'][i]/2 for i in range(2)];ahi=[a['center'][i]+a['size'][i]/2 for i in range(2)]
    blo=[b['center'][i]-b['size'][i]/2 for i in range(2)];bhi=[b['center'][i]+b['size'][i]/2 for i in range(2)]
    inter=math.prod(max(0,min(ahi[i],bhi[i])-max(alo[i],blo[i])) for i in range(2))
    union=math.prod(a['size'][:2])+math.prod(b['size'][:2])-inter
    return inter/union if union>0 else 0.

def match_objects(predictions,truth):
    pairs=[]
    for i,p in enumerate(predictions):
        for j,t in enumerate(truth):
            error=math.dist(p['center'][:2],t['center'][:2]);limit=.1 if t['classification']==1 else .15
            if p['classification']==t['classification'] and error<=limit and 0<math.prod(p['size'][:2])<=4*math.prod(t['size'][:2]):pairs.append((error,i,j))
    used_p=set();used_t=set();matches=[];he=[];de=[]
    for error,i,j in sorted(pairs):
        if i in used_p or j in used_t:continue
        used_p.add(i);used_t.add(j);p,t=predictions[i],truth[j]
        matches.append({'prediction':i,'truth':j,'center_error_m':error,'iou':bbox_iou(p,t)})
        if p.get('height_valid') and 'height' in t:he.append(abs(p['observed_height']-t['height']))
        if p.get('depth_valid') and 'depth' in t:de.append(abs(p['observed_depth']-t['depth']))
    return dict(tp=len(matches),fp=len(predictions)-len(matches),fn=len(truth)-len(matches),matches=matches,height_abs_errors=he,depth_abs_errors=de)
