"""Offline independent ray-box geometry and actual sensor statistics."""
import xml.etree.ElementTree as ET
import numpy as np

def raycast_boxes(directions,origin,boxes,range_min=.1,range_max=15.):
    directions=np.asarray(directions,dtype=np.float64);origin=np.asarray(origin,dtype=np.float64)
    ranges=np.full(len(directions),np.inf);labels=np.full(len(directions),-1,dtype=np.int32)
    parallel=np.abs(directions)<1e-14
    for index,box in enumerate(boxes):
        low=np.asarray(box['min'])-origin;high=np.asarray(box['max'])-origin
        a=np.divide(low,directions,out=np.zeros_like(directions),where=~parallel)
        b=np.divide(high,directions,out=np.zeros_like(directions),where=~parallel)
        lower=np.where(parallel,-np.inf,np.minimum(a,b)).max(axis=1)
        upper=np.where(parallel,np.inf,np.maximum(a,b)).min(axis=1)
        outside=(parallel&((low>0)|(high<0))).any(axis=1)
        distance=np.where(lower>=range_min,lower,upper)
        hit=(~outside)&(upper>=lower)&(distance>=range_min)&(distance<range_max)&(distance<ranges)
        ranges[hit]=distance[hit];labels[hit]=index
    return ranges,labels

def timing_stats(stamps,arrivals,period=.1):
    stamps=np.asarray(stamps,float);arrivals=np.asarray(arrivals,float)
    if len(stamps)<2 or len(stamps)!=len(arrivals):raise ValueError('at least two paired timestamps required')
    ds=np.diff(stamps);dw=np.diff(arrivals)
    if not(np.isfinite(ds).all() and np.isfinite(dw).all()) or np.any(ds<=0) or np.any(dw<=0):raise ValueError('timestamps must strictly increase')
    return {'sim_hz':float((len(stamps)-1)/(stamps[-1]-stamps[0])),
            'wall_hz':float((len(arrivals)-1)/(arrivals[-1]-arrivals[0])),
            'sim_interval_p95_ms':float(np.percentile(ds,95)*1000),
            'wall_interval_p95_ms':float(np.percentile(dw,95)*1000),
            'missing_scan_intervals':int(np.maximum(np.rint(ds/period).astype(int)-1,0).sum())}

def noise_stats(observed,expected):
    observed=np.asarray(observed,float);expected=np.broadcast_to(np.asarray(expected,float),observed.shape)
    mask=np.isfinite(observed)&np.isfinite(expected)
    errors=observed[mask]-expected[mask]
    return {'count':int(len(errors)),'mean_m':float(np.mean(errors)) if len(errors) else None,
            'std_m':float(np.std(errors)) if len(errors) else None,
            'mae_m':float(np.mean(np.abs(errors))) if len(errors) else None,
            'abs_error_p95_m':float(np.percentile(np.abs(errors),95)) if len(errors) else None}

def sdf_truth_consistency(text,truth):
    """Re-read actual exported SDF; do not trust generator's separate truth alone."""
    root=ET.fromstring(text);actual={}
    for model in root.findall('./world/model'):
        pose=np.fromstring(model.findtext('pose','0 0 0 0 0 0'),sep=' ')
        for collision in model.findall('./link/collision'):
            size_text=collision.findtext('geometry/box/size')
            if size_text:
                size=np.fromstring(size_text,sep=' ');offset=np.fromstring(collision.findtext('pose','0 0 0 0 0 0'),sep=' ')
                center=pose[:3]+offset[:3];actual[model.attrib['name']]=(center-size/2,center+size/2)
    expected={b['name']:b for b in truth['boxes']}
    if set(actual)!=set(expected):return False
    return all(np.allclose(actual[n][0],b['min'],atol=1e-9) and np.allclose(actual[n][1],b['max'],atol=1e-9) for n,b in expected.items())


def stream_cadence_checks(source_wall_hz, scan_wall_hz, cloud_timing, scan_stamps, cloud_stamps):
    return {
        'source_wall_frequency_at_least_9hz': source_wall_hz >= 9,
        'wall_frequency_at_least_9hz': scan_wall_hz >= 9,
        'cloud_wall_frequency_at_least_9hz': cloud_timing is not None and cloud_timing['wall_hz'] >= 9,
        'cloud_stamps_match_scans': bool(np.array_equal(scan_stamps, cloud_stamps)),
    }


def evaluate_run(run):
    import json
    from pathlib import Path
    run=Path(run)
    truth=json.loads((run/'ground_truth.json').read_text());config=truth['sensor_config']
    collection=json.loads((run/'collection.json').read_text())
    if not collection['passed']:return {'passed':False,'checks':{'collection_complete':False},'collection':collection}
    with np.load(run/'raw_scans.npz') as npz:data={k:npz[k] for k in npz.files}
    r=data['ranges'];state=data['return_state'];n=config['horizontal_samples']*config['vertical_samples']
    az=data['azimuth'].astype(float);el=data['elevation'].astype(float)
    dirs=np.column_stack((np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)))
    expected,labels=raycast_boxes(dirs,truth['sensor_origin'],truth['boxes'],config['range_min_m'],config['range_max_m'])
    noise=noise_stats(r,expected)
    timing=timing_stats(data['stamp_ns']*1e-9,data['arrival_monotonic'],1/config['update_rate_hz'])
    infos=json.loads((run/'sim_sensor_info.json').read_text());info=infos[-1]['values']
    native_stamps=np.array([i['stamp_ns'] for i in infos],dtype=np.int64)
    native_arrivals=np.array([i['arrival_monotonic'] for i in infos])
    native_timing=timing_stats(native_stamps*1e-9,native_arrivals,1/config['update_rate_hz'])
    # Diagnostics keep_last(1) may coalesce: use producer counters, not message count.
    source_count=int(infos[-1]['values']['bridge_received'])-int(infos[0]['values']['bridge_received'])
    native_timing['diagnostic_messages_received']=len(infos)
    native_timing['diagnostic_missing_intervals']=native_timing.pop('missing_scan_intervals')
    native_timing['sim_hz']=float(source_count/((native_stamps[-1]-native_stamps[0])*1e-9))
    native_timing['wall_hz']=float(infos[-1]['values']['native_update_wall_hz'])
    sigma=config['range_noise_stddev_m'];expected_valid=np.isfinite(expected)
    validity=float(np.mean((state==0)==expected_valid))
    h,v=config['horizontal_samples'],config['vertical_samples']
    meta=json.loads((run/'first_cloud.json').read_text())
    dtype=np.dtype({'names':['x','y','z','range','azimuth','elevation','horizontal_index','vertical_index','return_state'],
        'formats':['<f4']*6+['<u2','<u2','u1'],'offsets':[0,4,8,12,16,20,24,26,28],'itemsize':32})
    cloud=np.frombuffer((run/'first_cloud.bin').read_bytes(),dtype=dtype)
    paired_index=np.flatnonzero(data['stamp_ns']==meta['stamp_ns'])
    paired_range=r[int(paired_index[0])];paired_state=state[int(paired_index[0])]
    xyz=np.column_stack((cloud['x'],cloud['y'],cloud['z']));valid=paired_state==0
    cloud_errors=np.abs(xyz[valid]-paired_range[valid,None]*dirs[valid])
    cloud_xyz_error=float(cloud_errors.max()) if cloud_errors.size else 0.
    core={
      'collection_complete':collection['passed'],
      'sdf_truth_geometry_consistent':sdf_truth_consistency((run/'world.sdf').read_text(),truth),
      'full_lattice_preserved':r.shape[1]==n and state.shape==r.shape and all(len(data[k])==n for k in ('azimuth','elevation','horizontal_index','vertical_index','time_offset_sec')),
      'physical_ray_count':int(info['physical_ray_count'])==n,
      'requested_backend_matches': int(info.get('gpu_ray_backend', '0')) == (config.get('sensor_type') == 'gpu_ray'),
      'native_counts':int(info['horizontal_count'])==h and int(info['vertical_count'])==v,
      'row_major_indices':bool(np.array_equal(data['horizontal_index'],np.tile(np.arange(h),v)) and np.array_equal(data['vertical_index'],np.repeat(np.arange(v),h))),
      'angular_endpoints_and_order':bool(np.allclose(az.reshape(v,h),np.linspace(np.deg2rad(config['horizontal_min_deg']),np.deg2rad(config['horizontal_max_deg']),h)[None,:],atol=2e-7,rtol=0) and np.allclose(el.reshape(v,h),np.linspace(np.deg2rad(config['vertical_min_deg']),np.deg2rad(config['vertical_max_deg']),v)[:,None],atol=2e-7,rtol=0)),
      'simultaneous_acquisition':bool(np.all(data['time_offset_sec']==0) and np.all(data['scan_end_offset_ns']==0)),
      'actual_sensor_pose':all(abs(float(info['world_'+k])-want)<1e-6 for k,want in zip(('x','y','z','roll','pitch','yaw'),truth['sensor_origin']+truth['sensor_rpy'])),
      'native_range_limits':abs(float(info['range_min_m'])-.1)<1e-6 and abs(float(info['range_max_m'])-15)<1e-6,
      'organised_cloud':meta['height']==v and meta['width']==h and meta['point_step']==32 and len(cloud)==n and not meta['is_bigendian'],
      'cloud_ranges_states_preserved':bool(np.array_equal(cloud['range'],paired_range,equal_nan=True) and np.array_equal(cloud['return_state'],paired_state)),
      'cloud_xyz_and_invalid_nan':cloud_xyz_error<5e-6 and bool(np.isnan(xyz[~valid]).all()),
      'geometry_validity_agreement':validity>.9999,
      'simulation_frequency_10hz':9.5<=native_timing['sim_hz']<=10.5,
      'subscriber_sequences_contiguous':bool(np.all(np.diff(data['sequence'].astype(np.int64))==1)),
      'simulation_scan_intervals_contiguous':timing['missing_scan_intervals']==0,
      'bridge_has_no_rejected_frames':int(info['bridge_rejected'])==0,
      'no_motion_publishers':not collection['forbidden_motion_publishers'],
    }
    if noise['count']:
        core['range_noise_matches']=noise['mae_m']<2e-4 if sigma==0 else abs(noise['mean_m'])<max(.001,sigma*.1) and abs(noise['std_m']-sigma)<sigma*.2
    else:core['invalid_scene_has_no_fake_returns']=not np.any(state==0)
    role_counts={}
    for role in sorted({b['role'] for b in truth['boxes']}):
        mask=np.isin(labels,[i for i,b in enumerate(truth['boxes']) if b['role']==role])
        role_counts[role]=float(np.mean(np.sum((state==0)&mask,axis=1)))
    target={};first_points=truth['sensor_origin']+paired_range[:,None]*dirs
    for role in ('stone','pothole_bottom'):
        mask=np.isin(labels,[i for i,b in enumerate(truth['boxes']) if b['role']==role])&valid
        if mask.any():target[role+'_z_min_m']=float(first_points[mask,2].min());target[role+'_z_max_m']=float(first_points[mask,2].max())
    if truth['scene']=='pothole':
        b=next(b for b in truth['boxes'] if b['role']=='pothole_bottom');lo=np.array(b['min']);hi=np.array(b['max'])
        nx=max(1,int(np.ceil((hi[0]-lo[0])/.01)));ny=max(1,int(np.ceil((hi[1]-lo[1])/.01)))
        xx,yy=np.meshgrid(lo[0]+(np.arange(nx)+.5)*(hi[0]-lo[0])/nx,lo[1]+(np.arange(ny)+.5)*(hi[1]-lo[1])/ny)
        bottom=np.column_stack((xx.ravel(),yy.ravel(),np.full(xx.size,hi[2])));delta=bottom-truth['sensor_origin'];dist=np.linalg.norm(delta,axis=1)
        br,bi=raycast_boxes(delta/dist[:,None],truth['sensor_origin'],truth['boxes'],.1,15)
        bottom_index=truth['boxes'].index(b)
        target['theoretical_bottom_visible_grid_fraction']=float(np.mean((bi==bottom_index)&(np.abs(br-dist)<1e-5)))
        target['bottom_visibility_grid_cells']=int(xx.size)
    a=expected_valid
    measured_z=(truth['sensor_origin'][2]+r[:,a]*dirs[a,2]) if a.any() else np.empty((0,))
    cs=data['cloud_stamp_ns'];ca=data['cloud_arrival_monotonic'];within=(cs>=data['stamp_ns'][0])&(cs<=data['stamp_ns'][-1])
    cloud_timing=timing_stats(cs[within]*1e-9,ca[within],.1) if np.sum(within)>1 else None
    core.update(stream_cadence_checks(native_timing['wall_hz'], timing['wall_hz'], cloud_timing,
                                       data['stamp_ns'], cs[within]))
    return {'passed':all(core.values()),'checks':core,'scene':truth['scene'],'frames':len(r),'rays_per_frame':n,
        'horizontal_span_deg':[float(np.rad2deg(az.min())),float(np.rad2deg(az.max()))],
        'vertical_span_deg':[float(np.rad2deg(el.min())),float(np.rad2deg(el.max()))],
        'valid_points_mean':float(np.mean(np.sum(state==0,axis=1))),
        'invalid_points_mean':float(np.mean(np.sum(state!=0,axis=1))),
        'return_states':{str(i):int(np.sum(state==i)) for i in np.unique(state)},
        'timing':timing,'source_timing':native_timing,'cloud_timing':cloud_timing,
        'subscriber_sequence_gaps':int(np.maximum(np.diff(data['sequence'].astype(np.int64))-1,0).sum()),
        'bridge_readback':info,'range_noise':noise,'validity_agreement':validity,
        'cloud_xyz_max_error_m':cloud_xyz_error,'truth_associated_returns_per_frame':role_counts,'target_observations':target,
        'flat_world_z_mae_m':float(np.mean(np.abs(measured_z))) if truth['scene']=='flat' and measured_z.size else None,
        'limitation':'Sensor calibration and truth-associated ray visibility only; no detection algorithm, recall, depth estimator, temporal fusion or navigation.'}
