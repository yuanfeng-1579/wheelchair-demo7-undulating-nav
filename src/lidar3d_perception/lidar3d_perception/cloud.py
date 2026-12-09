"""Decode declared PointCloud2 fields including row padding and endianness."""
import numpy as np

def cloud_xyz(msg):
    fields={f.name:f for f in msg.fields}
    if any(n not in fields or fields[n].datatype!=7 or fields[n].count!=1 for n in 'xyz'):raise ValueError('float32 XYZ fields required')
    if msg.row_step<msg.width*msg.point_step or len(msg.data)<msg.row_step*msg.height:raise ValueError('truncated PointCloud2')
    if any(fields[n].offset+4>msg.point_step for n in 'xyz'):raise ValueError('XYZ outside point stride')
    dtype=np.dtype({'names':list('xyz'),'formats':[('>' if msg.is_bigendian else '<')+'f4']*3,
        'offsets':[fields[n].offset for n in 'xyz'],'itemsize':msg.point_step})
    p=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=memoryview(msg.data),strides=(msg.row_step,msg.point_step))
    return np.column_stack([p[n].ravel() for n in 'xyz'])

def cloud_lattice(msg):
    fields={f.name:f for f in msg.fields};names=['azimuth','elevation','horizontal_index','vertical_index','return_state']
    expected=[7,7,4,4,2];sizes=[4,4,2,2,1]
    if any(n not in fields or fields[n].datatype!=d or fields[n].count!=1 or fields[n].offset+s>msg.point_step for n,d,s in zip(names,expected,sizes)):
        raise ValueError('complete beam lattice fields required')
    if msg.row_step<msg.width*msg.point_step or len(msg.data)<msg.row_step*msg.height:raise ValueError('truncated beam lattice')
    endian='>' if msg.is_bigendian else '<'
    dt=np.dtype(dict(names=names,formats=[endian+x for x in ['f4','f4','u2','u2','u1']],offsets=[fields[n].offset for n in names],itemsize=msg.point_step))
    a=np.ndarray((msg.height,msg.width),dtype=dt,buffer=memoryview(msg.data),strides=(msg.row_step,msg.point_step))
    az=a['azimuth'].ravel();el=a['elevation'].ravel()
    if not np.isfinite(az).all() or not np.isfinite(el).all():raise ValueError('nonfinite beam angles')
    hi,vi=np.meshgrid(np.arange(msg.width),np.arange(msg.height))
    if not np.array_equal(a['horizontal_index'],hi) or not np.array_equal(a['vertical_index'],vi):raise ValueError('unordered beam lattice')
    return dict(shape=[msg.height,msg.width],directions=np.column_stack((np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el))),
        origin=[0.,0.,0.],return_state=a['return_state'].ravel().copy())
