"""Seeded independent physical terrain entities; labels are offline artifacts only."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull

def _prism(xy,plane,height,role,thickness=False):
    xy=np.asarray(xy,float);z=xy@np.asarray(plane[:2])+plane[2];n=len(xy)
    bottom=z-height if thickness else z;top=z if thickness else z+height
    vertices=np.vstack((np.column_stack((xy,bottom)),np.column_stack((xy,top))))
    faces=[]
    for i in range(1,n-1):faces.extend([[0,i+1,i],[n,n+i,n+i+1]])
    for i in range(n):
        j=(i+1)%n;faces.extend([[i,j,n+j],[i,n+j,n+i]])
    return dict(role=role,vertices=vertices.tolist(),faces=faces)

def make_trial(seed,distance=1.,kind='stone',shape=None,dimensions=None,road_plane=None):
    dims=dict(dimensions or {})
    if any(k not in ['height','length','width','depth'] or not np.isfinite(v) or v<=0 for k,v in dims.items()):raise ValueError('invalid target dimensions')
    if dims.get('depth',.05)>=.4:raise ValueError('pit exceeds road thickness')
    rng=np.random.default_rng(seed);plane=[float(rng.uniform(-.015,.015)),float(rng.uniform(-.015,.015)),float(rng.uniform(-.025,.025))]
    if road_plane is not None:
        if len(road_plane)!=3 or not np.isfinite(road_plane).all():raise ValueError('finite three coefficient road plane required')
        plane=list(map(float,road_plane))
    meshes=[_prism([[-2,-2],[8,-2],[8,2],[-2,2]],plane,.4,'ground',True)];truth=[]
    if kind not in ['stone','flat','pit','occluded']:raise ValueError('unsupported trial kind')
    if kind=='stone':
        shape=shape or ('box' if seed%2==0 else 'irregular')
        if shape=='box':xy=np.array([[-.05,-.05],[.05,-.05],[.05,.05],[-.05,.05]])
        elif shape=='irregular':
            angles=np.arange(8)*math.pi/4;radii=rng.uniform(.75,1,8);xy=np.column_stack((np.cos(angles)*radii,np.sin(angles)*radii))
            xy=xy[ConvexHull(xy).vertices];xy=(xy-(xy.max(axis=0)+xy.min(axis=0))/2)/(xy.max(axis=0)-xy.min(axis=0))*.1
        else:raise ValueError('unknown stone shape')
        yaw=float(rng.uniform(-.45,.45));rot=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
        xy=xy@rot.T;extent=xy.max(axis=0)-xy.min(axis=0)
        # Keep both horizontal envelopes >=10cm after rotation.
        xy*=np.maximum(1,.1/extent);xy[:,0]+=distance-xy[:,0].min();xy[:,1]+=rng.uniform(-.45,.45)
        if dimensions is not None:
            lo=xy.min(axis=0);extent=xy.max(axis=0)-lo;xy=(xy-lo)/extent*[dims.get('length',.1),dims.get('width',.1)]+lo
        height=dims.get('height',.05)
        mesh=_prism(xy,plane,height,'stone');meshes.append(mesh);v=np.array(mesh['vertices']);lo,hi=v.min(axis=0),v.max(axis=0)
        truth=[dict(classification=1,center=((lo+hi)/2).tolist(),size=(hi-lo).tolist(),height=height,shape=shape,near_edge_distance=distance)]
    if kind in ['pit','occluded']:
        from .pit_trials import pit_meshes
        shape=shape or 'rectangle';length,width,depth=(.3,.3,.05) if kind=='pit' else (.2,.3,.1)
        length,width,depth=dims.get('length',length),dims.get('width',width),dims.get('depth',depth)
        meshes,target=pit_meshes(plane,distance,float(rng.uniform(-.4,.4)),length,width,depth,shape)
        truth=[target]
    return dict(seed=int(seed),kind=kind,shape=shape,road_plane=plane,meshes=meshes,truth=truth,
                note='Offline geometry/labels; detector consumes only cloud and TF.')

def write_entity(trial,directory,name):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    root=ET.Element('sdf',version='1.6');model=ET.SubElement(root,'model',name=name);ET.SubElement(model,'static').text='true'
    for i,m in enumerate(trial['meshes']):
        obj=directory/f'{name}_{i}.obj'
        with obj.open('x') as f:
            for v in m['vertices']:f.write('v '+' '.join(map(str,v))+'\n')
            for face in m['faces']:f.write('f '+' '.join(str(j+1) for j in face)+'\n')
        link=ET.SubElement(model,'link',name=f'part_{i}')
        for kind in ['collision','visual']:
            item=ET.SubElement(link,kind,name=kind);mesh=ET.SubElement(ET.SubElement(item,'geometry'),'mesh');ET.SubElement(mesh,'uri').text=str(obj.resolve())
            if kind=='visual':
                material=ET.SubElement(item,'material');color='0.85 0.25 0.05 1' if m['role']=='stone' else '.3 .3 .3 1'
                ET.SubElement(material,'ambient').text=color;ET.SubElement(material,'diffuse').text=color
    ET.indent(root);return ET.tostring(root,encoding='unicode')
