"""Pre-registered independent cases; no algorithm outputs enter this generator."""
from itertools import product

def core_cases(count=50,seed_base=210000,cohort='core'):
    if not isinstance(count,int) or count<1:raise ValueError('positive integer count required')
    cases=[]
    for group,kind,distance in [('stone10','stone',1.),('stone15','stone',1.5),('pit10','pit',1.),('pit15','pit',1.5),('occluded','occluded',3.),('flat','flat',1.)]:
        for i in range(count):
            shape=('box' if i%2==0 else 'irregular') if kind=='stone' else ('rectangle' if kind=='occluded' or i%2==0 else 'bowl') if kind in ['pit','occluded'] else None
            dims=dict(height=.05,length=.1,width=.1) if kind=='stone' else dict(depth=.1 if kind=='occluded' else .05,length=.2 if kind=='occluded' else .3,width=.3) if kind in ['pit','occluded'] else {}
            cases.append(dict(id=f'{group}_{i:03d}',cohort=cohort,group=group,kind=kind,distance=distance,shape=shape,dimensions=dims,seed=seed_base+len(cases),lines=128,sigma=.01))
    return cases

def exploration_cases(repeats=3,seed_base=310000):
    if repeats<1:raise ValueError('positive repeat count required')
    cases=[]
    for kind,sizes in [('stone',[.05,.1,.2]),('pit',[.1,.2,.3,.5])]:
        for vertical,size,distance in product([.02,.03,.05,.08,.1],sizes,[.6,1.,1.5,2.,3.,4.,5.]):
            for i in range(repeats):
                shape=('box' if i%2==0 else 'irregular') if kind=='stone' else ('rectangle' if i%2==0 else 'bowl')
                dims={('height' if kind=='stone' else 'depth'):vertical,'length':size,'width':size}
                cases.append(dict(id=f'{kind}_v{round(vertical*1000):04d}_s{round(size*1000):04d}_d{round(distance*1000):04d}_{i:02d}',cohort='exploration',group=kind+'_grid',kind=kind,distance=distance,shape=shape,dimensions=dims,seed=seed_base+len(cases),lines=128,sigma=.01))
    return cases

def sensor_cases(repeats=5,seed_base=410000):
    base=core_cases(repeats,seed_base,'sensor');cases=[]
    for lines,sigma in product([64,128],[0.,.01,.02]):
        for case in base:cases.append(dict(case,id=f'v{lines:03d}_n{round(sigma*100):02d}_'+case['id'],lines=lines,sigma=sigma))
    return cases
