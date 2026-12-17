#!/usr/bin/env python3
"""Evidence-only manual forward/braking analysis; CLI outputs EPISODE/analysis/.

Exit 0: eligible observation windows; 2: degraded report; 1: failure report.
No ROS publishers, hardware access, GGV, latest or profile writes.
Run from the product. Episode snapshots are evidence, never executable inputs.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import html
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
import sys
import struct
from bisect import bisect_left, bisect_right
from collections import Counter
import numpy as np

VERSION = 'manual-model-evidence-2-brake-events'
TELEMETRY = '/vehicle/status/chassis_telemetry'
TX = '/vehicle/status/chassis_command_trace'
IMU = '/sensing/imu/raw/imu_data'
DEFAULTS = dict(maximum_chassis_gap_sec=0.15, maximum_pairing_sec=0.08,
    maximum_reference_pairing_sec=0.10,
    maximum_imu_gap_sec=0.025, maximum_reference_gap_sec=0.30,
    capability_window_sec=1.0, speed_bin_width_mps=0.5, minimum_forward_speed_mps=0.3,
    straight_maximum_abs_steering_rad=0.05, straight_maximum_abs_yaw_rate_radps=0.2,
    steady_acceleration_mps2=0.2, baseline_seconds=2.0, stationary_speed_mps=0.05,
    maximum_stationary_accel_stddev_mps2=0.2, maximum_stationary_gyro_stddev_radps=0.05,
    pwm_neutral_us=1500, pwm_neutral_tolerance_us=5, pwm_min_us=1000, pwm_max_us=2000)
TS_COLUMNS = ['timestamp_ns','bag_timestamp_ns','rx_steady_time_ns','rx_read_sequence','capture_sequence',
    'sequence','dt_ms','status_flags','status_bits','esc_pwm_us','esc_action','pwm_region','input_class',
    'esc_speed_mps','esc_valid','direction_known','hall_speed_mmps','steering_pwm_estimate_rad',
    'yaw_kinematic_estimate_rad_s','host_burst','clock_regression','sequence_class','gap_before',
    'reference_timestamp_ns','reference_age_sec','ground_longitudinal_estimate_mps',
    'reference_derivative_start_ns','reference_derivative_end_ns','reference_valid',
    'imu_timestamp_ns','imu_acceleration_x_mps2','imu_acceleration_y_mps2','imu_yaw_rate_radps',
    'eligible_forward_pair','raw_frame_hex']
SEG_COLUMNS = ['start_ns','end_ns','duration_sec','input_class','direction','speed_bin_low_mps',
    'speed_bin_high_mps','speed_mean_mps','speed_min_mps','speed_max_mps','speed_band_crossing','acceleration_mps2','imu_acceleration_mean_mps2',
    'pwm_mean_us','reference_support_start_ns','reference_support_end_ns','evidence_only']

def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''): h.update(b)
    return h.hexdigest()

def clean(value):
    if isinstance(value,dict): return {k:clean(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)): return [clean(v) for v in value]
    if isinstance(value,np.generic): value=value.item()
    if isinstance(value,float) and not math.isfinite(value): return None
    return value

def save_json(path,value):
    Path(path).write_text(json.dumps(clean(value),ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def numeric(value):
    v=float(value)
    if not math.isfinite(v): raise ValueError('nonfinite numeric field')
    return v

def integer(value):
    if isinstance(value,str): return int(value,16) if value.lower().startswith('0x') else int(value)
    return int(value)

def configuration(path):
    import yaml
    doc=yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(doc,dict): raise ValueError('configuration must be a mapping')
    cfg={**DEFAULTS, **{k:v for k,v in doc.get('analysis',{}).items() if k in DEFAULTS}}
    for k,v in cfg.items():
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or v<=0:
            raise ValueError('invalid analysis setting: '+k)
    if not cfg['pwm_min_us'] < cfg['pwm_neutral_us'] < cfg['pwm_max_us']:
        raise ValueError('invalid PWM bounds')
    return doc,cfg

def verify_seal(episode):
    raw=episode/'raw'
    manifest=episode/'manifests/recording_seal.json'
    if not manifest.is_file():manifest=episode/'manifests/session_manifest.json'
    session=json.loads(manifest.read_text(encoding='utf-8'))
    sealed=session.get('status')=='SEALED' or session.get('recording_status')=='SEALED' or session.get('recording')=='SEALED'
    if isinstance(session.get('recording'),dict): sealed |= session['recording'].get('status')=='SEALED'
    if not sealed: raise ValueError('recording is not SEALED')
    checksum=episode/'manifests/raw_sha256.txt'
    checks=[];targets=set()
    for line in checksum.read_text(encoding='utf-8').splitlines():
        if not line.strip(): continue
        m=re.fullmatch(r'([0-9a-fA-F]{64}) [ *](.+)',line)
        if not m: raise ValueError('malformed raw_sha256 entry')
        expected,name=m.groups();rel=PurePosixPath(name)
        if rel.is_absolute() or '..' in rel.parts or rel.parts[0]!='raw':
            raise ValueError('raw checksum must be relative to episode/raw')
        target=episode.joinpath(*rel.parts)
        if target.is_symlink() or not target.resolve().is_relative_to(raw.resolve()):
            raise ValueError('raw path escapes episode')
        if target in targets: raise ValueError('duplicate raw checksum entry')
        targets.add(target)
        actual=digest(target)
        checks.append(dict(path=rel.as_posix(),expected_sha256=expected.lower(),actual_sha256=actual,
                           passed=actual==expected.lower()))
    actual_files={p for p in raw.rglob('*') if p.is_file()}
    if not targets or actual_files!=targets: raise ValueError('raw manifest does not exactly cover raw files')
    if not all(c['passed'] for c in checks): raise ValueError('raw SHA256 mismatch: '+str([c['path'] for c in checks if not c['passed']]))
    return dict(status='SEALED_VERIFIED',seal_manifest_path=manifest.relative_to(episode).as_posix(),seal_manifest_sha256=digest(manifest),
                raw_manifest_sha256=digest(checksum),raw_files=checks,session=session)

def decode_feedback(kv,stamp,bag_stamp):
    if kv.get('schema_version')!='1' or kv.get('event')!='rx': raise ValueError('unsupported telemetry schema/event')
    row=dict(timestamp_ns=stamp,bag_timestamp_ns=bag_stamp)
    for k in ['rx_steady_time_ns','capture_sequence','sequence','dt_ms','status_flags','status_bits','esc_pwm_us']:
        row[k]=integer(kv[k])
    row['rx_read_sequence']=integer(kv['rx_read_sequence']) if 'rx_read_sequence' in kv else None
    for k in ['esc_speed_mps','hall_speed_mmps','steering_pwm_estimate_rad','yaw_kinematic_estimate_rad_s']:
        row[k]=numeric(kv[k])
    row['esc_action']=str(kv['esc_action']).upper()
    row['esc_action']={'0':'UNKNOWN','1':'NEUTRAL','2':'DRIVE','3':'BRAKE'}.get(row['esc_action'],row['esc_action'])
    row['raw_frame_hex']=kv['raw_frame_hex']
    raw=bytes.fromhex(row['raw_frame_hex'])
    if len(raw)!=24 or not 0<=row['sequence']<=255: raise ValueError('invalid telemetry frame/sequence size')
    bcc=0
    for byte in raw[:22]:bcc ^= byte
    if raw[0]!=0x7b or raw[21]!=0xa1 or raw[23]!=0x7d or bcc!=raw[22]:
        raise ValueError('raw telemetry header/protocol/tail/BCC mismatch')
    decoded=struct.unpack('>BBBihhhHHIB',raw[:22])
    expected=dict(status_flags=decoded[1],sequence=decoded[2],hall_speed_mmps=decoded[3],
        esc_speed_mps=decoded[4]*.001,steering_pwm_estimate_rad=decoded[5]*.001,
        yaw_kinematic_estimate_rad_s=decoded[6]*.001,esc_pwm_us=decoded[7],dt_ms=decoded[8],status_bits=decoded[9])
    if any(abs(row[k]-v)>0.00000051 for k,v in expected.items()):
        raise ValueError('Diagnostic fields disagree with original raw frame')
    if row['esc_action']!=['UNKNOWN','NEUTRAL','DRIVE','BRAKE'][(raw[1]>>6)&3]:
        raise ValueError('Diagnostic ESC action disagrees with raw flags')
    bits=row['status_bits']; moving=bool(bits&(1<<6)); stopped=bool(bits&(1<<12))
    fresh=all(bits&(1<<b) for b in (20,21,22))
    row['esc_valid']=bool(fresh and moving!=stopped and ((stopped and row['esc_speed_mps']==0) or (moving and row['esc_speed_mps']!=0)))
    row['direction_known']=bool(bits&(1<<23))
    row['steering_valid']=bool(bits&(1<<8))
    row['esc_stopped']=bool(row['esc_valid'] and stopped)
    return row

def read_bag(raw):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(raw),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    topics={t.name:t.type for t in reader.get_all_topics_and_types()}
    selected={k:get_message(v) for k,v in topics.items() if k in (IMU,TELEMETRY,TX)}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(selected)))
    out=dict(feedback=[],imu=[],tx_messages=0,rx_errors=[],decode_errors=[],topic_types=topics,decoder_evidence=[])
    while reader.has_next():
        topic,data,bag_stamp=reader.read_next()
        if topic not in selected: continue
        if topic==TX:
            out['tx_messages']+=1
            continue
        try:
            msg=deserialize_message(data,selected[topic]);s=msg.header.stamp
            stamp=int(s.sec)*1000000000+int(s.nanosec)
            if topic==IMU:
                out['imu'].append(dict(timestamp_ns=stamp,bag_timestamp_ns=bag_stamp,
                    accel=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z],
                    omega=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
                    quaternion=[msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w],
                    orientation_available=msg.orientation_covariance[0]!=-1,frame_id=msg.header.frame_id))
            else:
                for status in msg.status:
                    kv={v.key:v.value for v in status.values}
                    if status.name!='rc_chassis_feedback':
                        out['decoder_evidence'].append(dict(timestamp_ns=stamp,name=status.name,values=kv));continue
                    if kv.get('event')=='rx_error':
                        out['rx_errors'].append(dict(timestamp_ns=stamp,bag_timestamp_ns=bag_stamp,values=kv));continue
                    out['feedback'].append(decode_feedback(kv,stamp,bag_stamp))
                    stats={k:v for k,v in kv.items() if any(w in k for w in ['count','error','discard','decoder'])}
                    if stats:out['decoder_evidence'].append(dict(timestamp_ns=stamp,values=stats))
        except Exception as exc:
            out['decode_errors'].append(dict(topic=topic,bag_timestamp_ns=bag_stamp,reason=str(exc)))
    return out

def mark_feedback(rows,cfg):
    counts=Counter();batches=Counter((r['rx_read_sequence'],r['timestamp_ns'],r['rx_steady_time_ns']) for r in rows)
    stamps=Counter(r['timestamp_ns'] for r in rows)
    prev=None
    for r in rows:
        r['host_burst']=batches[(r['rx_read_sequence'],r['timestamp_ns'],r['rx_steady_time_ns'])]>1 or stamps[r['timestamp_ns']]>1
        r['clock_regression']=False;r['sequence_class']='first';r['gap_before']=False
        if prev:
            r['clock_regression']=r['timestamp_ns']<prev['timestamp_ns'] or r['rx_steady_time_ns']<prev['rx_steady_time_ns']
            delta=(r['sequence']-prev['sequence'])%256
            r['sequence_class']='continuous' if delta==1 else 'duplicate' if delta==0 else 'loss' if delta<128 else 'out_of_order'
            r['capture_sequence_discontinuity']=r['capture_sequence']!=prev['capture_sequence']+1
            r['gap_before']=bool(r['timestamp_ns']-prev['timestamp_ns']>cfg['maximum_chassis_gap_sec']*1e9
                or r['sequence_class']!='continuous' or r['capture_sequence_discontinuity'] or r['clock_regression'])
        pwm=r['esc_pwm_us'];center=cfg['pwm_neutral_us'];tol=cfg['pwm_neutral_tolerance_us']
        r['pwm_region']='invalid' if not cfg['pwm_min_us']<=pwm<=cfg['pwm_max_us'] else 'above_neutral' if pwm>center+tol else 'below_neutral' if pwm<center-tol else 'neutral'
        action=r['esc_action']
        r['input_class']='drive' if r['pwm_region']=='above_neutral' and action=='DRIVE' else 'brake' if r['pwm_region']=='below_neutral' and action=='BRAKE' else 'coast' if r['pwm_region']=='neutral' and action=='NEUTRAL' else 'unconfirmed'
        r['timing_valid']=r['timestamp_ns']>0 and not r['host_burst'] and not r['clock_regression'] and not r['gap_before']
        counts[r['sequence_class']]+=1
        prev=r
    return dict(sequence_counts=dict(counts),host_burst_frames=sum(r['host_burst'] for r in rows),
                clock_regressions=sum(r['clock_regression'] for r in rows),gap_frames=sum(r['gap_before'] for r in rows),
                invalid_esc_frames=sum(not r['esc_valid'] for r in rows),
                unknown_direction_frames=sum(not r['direction_known'] for r in rows),
                input_classes=dict(Counter(r['input_class'] for r in rows)))

def load_reference(analysis,raw_checks,config_path):
    result=json.loads((analysis/'lio_result.json').read_text(encoding='utf-8'))
    if result.get('status')!='PASS': return [],result
    p=result.get('provenance',{});quality=result.get('quality',{})
    if not all(p.get(k) is True for k in ['no_gnss','no_ths','no_esc','no_ekf','no_ndt','raw_unchanged']):
        raise ValueError('LIO provenance does not verify independent inputs/raw preservation')
    if p.get('config_sha256')!=digest(config_path): raise ValueError('LIO configuration mismatch')
    recorded={Path(k).name:v for k,v in p.get('input_sha256',{}).items()}
    if any(recorded.get(Path(c['path']).name)!=c['actual_sha256'] for c in raw_checks if c['path'].endswith(('.db3','metadata.yaml'))):
        raise ValueError('LIO input hash does not match episode')
    if not quality.get('gates') or not all(v is True for v in quality['gates'].values()):
        raise ValueError('LIO quality gates absent or rejected')
    path=analysis/'lio_reference.csv'
    if result.get('reference_sha256')!=digest(path): raise ValueError('LIO reference hash mismatch')
    rows=[]
    with path.open(newline='',encoding='utf-8') as f:
        for x in csv.DictReader(f):
            t=integer(x['timestamp_ns']);a=integer(x['derivative_start_ns']);b=integer(x['derivative_end_ns'])
            valid=x['valid']=='1' and x['degenerate']=='0' and a<t<b
            rows.append(dict(timestamp_ns=t,velocity_x_mps=numeric(x['velocity_x_mps']),
                speed_mps=numeric(x['speed_mps']),derivative_start_ns=a,derivative_end_ns=b,valid=valid))
    if any(b['timestamp_ns']<=a['timestamp_ns'] for a,b in zip(rows,rows[1:])):
        raise ValueError('nonmonotonic LIO timestamps')
    return rows,result

def nearest(rows,t,max_age):
    if not rows:return None
    i=bisect_left(rows,t,key=lambda r:r['timestamp_ns']);candidates=[j for j in [i-1,i] if 0<=j<len(rows)]
    j=min(candidates,key=lambda j:abs(rows[j]['timestamp_ns']-t))
    return rows[j] if abs(rows[j]['timestamp_ns']-t)<=max_age*1e9 else None

def rotation(q):
    q=np.asarray(q,float);norm=np.linalg.norm(q)
    if not np.isfinite(q).all() or not .98<=norm<=1.02:raise ValueError('invalid IMU quaternion')
    x,y,z,w=q/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def imu_series(samples,refs,feedback,doc,cfg):
    result=dict(status='DEGRADED',reason='no verified stationary baseline',baseline_source=None)
    if len(samples)<3:return [],result
    vehicle=doc.get('vehicle',{})
    for key in ['imu_translation_base_m','imu_rotation_rpy_rad','gravity_mps2']:
        if key not in vehicle:return [],dict(result,reason='missing vehicle geometry: '+key)
    r,p,y=map(float,vehicle['imu_rotation_rpy_rad']);cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);cy,sy=math.cos(y),math.sin(y)
    R=np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
    lever=np.asarray(vehicle['imu_translation_base_m'],float);g=float(vehicle['gravity_mps2'])
    t=np.array([s['timestamp_ns'] for s in samples],dtype=np.int64)
    force=np.array([s['accel'] for s in samples],float);omega=np.array([s['omega'] for s in samples],float)@R.T
    corrected=np.full_like(force,np.nan);valid=np.zeros(len(t),bool)
    for i in range(1,len(t)-1):
        ds=np.diff(t[i-1:i+2])*1e-9
        if (ds<=0).any() or (ds>cfg['maximum_imu_gap_sec']).any() or t[i]<=0:continue
        if not samples[i]['orientation_available'] or samples[i].get('frame_id')!='imu_link':continue
        if not np.isfinite(force[i]).all() or not np.isfinite(omega[i-1:i+2]).all():continue
        try:
            Q=rotation(samples[i]['quaternion']);alpha=(omega[i+1]-omega[i-1])/((t[i+1]-t[i-1])*1e-9)
            corrected[i]=(Q@R.T).T@(Q@force[i]+[0,0,-g])-np.cross(alpha,lever)-np.cross(omega[i],np.cross(omega[i],lever))
            valid[i]=True
        except ValueError:pass
    stationary=np.zeros(len(t),bool)
    # Bias only from a complete contiguous initial stationary interval. Never fill gaps.
    source='independent_lio_estimate' if refs else 'esc_stopped_candidate_not_ground_verified'
    for i,stamp in enumerate(t):
        ref=nearest(refs,int(stamp),cfg['maximum_reference_pairing_sec'])
        fb=nearest(feedback,int(stamp),cfg['maximum_pairing_sec']) if not refs else None
        stationary[i]=bool(valid[i] and (ref and ref['valid'] and ref['speed_mps']<=cfg['stationary_speed_mps'] or
            fb and fb['timing_valid'] and fb['esc_stopped']))
    indices=np.where(stationary)[0];chosen=None
    for part in np.split(indices,np.where(np.diff(indices)>1)[0]+1):
        if not len(part):continue
        if t[part[0]]-t[0]>5e9:break
        end=np.searchsorted(t,t[part[0]]+cfg['baseline_seconds']*1e9)
        if end>part[-1] or end>=len(t):continue
        part=np.arange(part[0],end+1)
        if not stationary[part].all() or np.diff(t[part]).max()>cfg['maximum_imu_gap_sec']*1e9:continue
        if np.std(corrected[part],axis=0).max()>cfg['maximum_stationary_accel_stddev_mps2'] or np.std(omega[part],axis=0).max()>cfg['maximum_stationary_gyro_stddev_radps']:continue
        if np.max(np.linalg.norm(omega[part],axis=1))>.15 or np.linalg.norm(np.mean(corrected[part],axis=0))>.5:continue
        chosen=part;break
    if chosen is not None:
        bias=np.mean(corrected[chosen],axis=0);gbias=np.mean(omega[chosen],axis=0)
        corrected-=bias;omega-=gbias
        result=dict(status='PASS' if refs else 'DEGRADED',reason='stationary bias estimated',baseline_source=source,
            baseline_samples=len(chosen),baseline_start_ns=int(t[chosen[0]]),baseline_end_ns=int(t[chosen[-1]]),
            acceleration_bias_mps2=bias.tolist(),gyro_bias_radps=gbias.tolist())
    output=[dict(timestamp_ns=int(stamp),acceleration_x_mps2=float(corrected[i,0]),
        acceleration_y_mps2=float(corrected[i,1]),yaw_rate_radps=float(omega[i,2]),
        valid=bool(valid[i] and chosen is not None)) for i,stamp in enumerate(t)]
    result.update(samples=len(t),corrected_samples=int(valid.sum()),no_interpolation=True)
    result['reference_nearest_pairing_limit_sec']=cfg['maximum_reference_pairing_sec']
    result['reference_time_uncertainty']='Nearest native scan estimate, up to stated pairing limit; centered velocity support adds temporal averaging. Not instantaneous ground truth.'
    return output,result

def pair_rows(rows,refs,imu,cfg):
    for r in rows:
        t=r['timestamp_ns'];ref=nearest(refs,t,cfg['maximum_reference_pairing_sec']);sensor=nearest(imu,t,cfg['maximum_imu_gap_sec'])
        r.update(reference_valid=False,eligible_forward_pair=False)
        if ref:
            r.update(reference_timestamp_ns=ref['timestamp_ns'],reference_age_sec=abs(t-ref['timestamp_ns'])*1e-9,
                ground_longitudinal_estimate_mps=ref['velocity_x_mps'] if ref['valid'] else None,
                reference_derivative_start_ns=ref['derivative_start_ns'],reference_derivative_end_ns=ref['derivative_end_ns'],reference_valid=ref['valid'])
        if sensor:
            r['imu_timestamp_ns']=sensor['timestamp_ns']
            for k in ['acceleration_x_mps2','acceleration_y_mps2','yaw_rate_radps']:
                r['imu_'+k]=sensor[k] if sensor['valid'] else None
        r['eligible_forward_pair']=bool(ref and ref['valid'] and ref['velocity_x_mps']>=cfg['minimum_forward_speed_mps']
            and r['timing_valid'] and r['esc_valid'] and r['direction_known'] and r['esc_speed_mps']>=0
            and r['steering_valid'] and r['input_class']!='unconfirmed' and sensor and sensor['valid'])

def complete_interval(rows,start,end,max_gap,predicate):
    # Bracket the whole interval. Endpoints alone never certify missing middle data.
    if not rows or end<=start:return None
    a=bisect_right(rows,start,key=lambda r:r['timestamp_ns'])-1;b=bisect_left(rows,end,key=lambda r:r['timestamp_ns'])
    if a<0 or b>=len(rows):return None
    chosen=rows[a:b+1]
    gaps=np.diff([r['timestamp_ns'] for r in chosen])
    if not len(gaps) or (gaps<=0).any() or gaps.max()>max_gap*1e9 or not all(predicate(r) for r in chosen):return None
    return chosen

def extract_segments(rows,refs,imu,cfg,rx_errors):
    segments=[];next_start=-1
    for i,ref in enumerate(refs):
        start=ref['timestamp_ns']
        if start<next_start or not ref['valid']:continue
        j=bisect_left(refs,start+cfg['capability_window_sec']*1e9,key=lambda r:r['timestamp_ns'])
        if j>=len(refs):continue
        end=refs[j]['timestamp_ns'];subset=refs[i:j+1]
        a=min(r['derivative_start_ns'] for r in subset);b=max(r['derivative_end_ns'] for r in subset)
        if not complete_interval(refs,a,b,cfg['maximum_reference_gap_sec'],lambda r:r['valid']):continue
        fb=complete_interval(rows,a,b,cfg['maximum_chassis_gap_sec'],lambda r:r['eligible_forward_pair'])
        im=complete_interval(imu,a,b,cfg['maximum_imu_gap_sec'],lambda r:r['valid'])
        if not fb or not im or any(a<=x['timestamp_ns']<=b for x in rx_errors):continue
        kinds={r['input_class'] for r in fb}
        if len(kinds)!=1:continue
        velocities=np.array([r['velocity_x_mps'] for r in subset]);bins=np.floor(velocities/cfg['speed_bin_width_mps'])
        if np.min(velocities)<cfg['minimum_forward_speed_mps']:continue
        mean_speed=float(np.mean(velocities));band=math.floor(mean_speed/cfg['speed_bin_width_mps'])
        steer=[r['steering_pwm_estimate_rad'] for r in fb];yaw=[r['yaw_rate_radps'] for r in im]
        straight=max(abs(v) for v in steer)<=cfg['straight_maximum_abs_steering_rad'] and max(abs(v) for v in yaw)<=cfg['straight_maximum_abs_yaw_rate_radps']
        direction='straight' if straight else 'left' if min(steer)>0 and min(yaw)>0 else 'right' if max(steer)<0 and max(yaw)<0 else 'mixed_turn'
        duration=(end-start)*1e-9;acc=(velocities[-1]-velocities[0])/duration
        segments.append(dict(start_ns=start,end_ns=end,duration_sec=duration,input_class=next(iter(kinds)),direction=direction,
            speed_bin_low_mps=float(band*cfg['speed_bin_width_mps']),speed_bin_high_mps=float((band+1)*cfg['speed_bin_width_mps']),
            speed_mean_mps=mean_speed,speed_min_mps=float(velocities.min()),speed_max_mps=float(velocities.max()),
            speed_band_crossing=len(set(bins))>1,acceleration_mps2=float(acc),
            imu_acceleration_mean_mps2=float(np.mean([x['acceleration_x_mps2'] for x in im])),
            pwm_mean_us=float(np.mean([x['esc_pwm_us'] for x in fb])),reference_support_start_ns=a,reference_support_end_ns=b,evidence_only=True))
        next_start=end
    return segments

def distributions(segments):
    out=[]
    keys=sorted({(s['speed_bin_low_mps'],s['input_class'],s['direction']) for s in segments})
    for key in keys:
        group=[s for s in segments if (s['speed_bin_low_mps'],s['input_class'],s['direction'])==key]
        values=[s['acceleration_mps2'] for s in group]
        out.append(dict(speed_bin_low_mps=key[0],speed_bin_high_mps=group[0]['speed_bin_high_mps'],input_class=key[1],direction=key[2],
            windows=len(group),duration_sec=sum(s['duration_sec'] for s in group),
            acceleration_p10_mps2=float(np.quantile(values,.1)),acceleration_median_mps2=float(np.median(values)),
            acceleration_p90_mps2=float(np.quantile(values,.9)),observed_min_mps2=min(values),observed_max_mps2=max(values)))
    return out

def extract_brake_events(rows,cfg):
    """Descriptive input events, independent of strict performance windows.

    A below-neutral pulse needs an observed ESC BRAKE action. Neutral BRAKE
    tails are counted separately. Matched reference endpoints are nearest-scan
    estimates already in paired rows, NOT native event-boundary observations.
    No deceleration, stop or actuator-delay estimate is inferred here.
    """
    def yes(value):return str(value).lower() in ('true','1')
    def number(value):
        try:
            x=float(value)
            return x if math.isfinite(x) else None
        except (ValueError,TypeError):return None
    def stamp(r):return int(r['timestamp_ns'])
    def region(r):
        p=number(r.get('esc_pwm_us'))
        if p is None or not cfg['pwm_min_us']<=p<=cfg['pwm_max_us']:return 'invalid'
        if p<cfg['pwm_neutral_us']-cfg['pwm_neutral_tolerance_us']:return 'below_neutral'
        if p>cfg['pwm_neutral_us']+cfg['pwm_neutral_tolerance_us']:return 'above_neutral'
        return 'neutral'
    def brake(r):return str(r.get('esc_action','')).upper() in ('BRAKE','3')
    def continuous(a,b):
        return (0<=stamp(b)-stamp(a)<=cfg['maximum_chassis_gap_sec']*1e9
                and not yes(b.get('gap_before',False)) and not yes(b.get('clock_regression',False)))
    def endpoint(r):
        return dict(timestamp_ns=stamp(r),capture_sequence=r.get('capture_sequence'),
            esc_pwm_us=number(r.get('esc_pwm_us')),esc_action=r.get('esc_action'),
            esc_speed_mps=number(r.get('esc_speed_mps')),esc_valid=yes(r.get('esc_valid')),
            direction_known=yes(r.get('direction_known')))
    events=[];i=0
    while i<len(rows):
        if region(rows[i])!='below_neutral':i+=1;continue
        start=i;i+=1
        while i<len(rows) and region(rows[i])=='below_neutral' and continuous(rows[i-1],rows[i]):i+=1
        pulse=rows[start:i];confirmed=[r for r in pulse if brake(r)]
        if not confirmed:continue  # Includes reverse DRIVE: low PWM alone is not braking.
        tail=[];j=i
        if brake(pulse[-1]):
            while j<len(rows) and region(rows[j])=='neutral' and brake(rows[j]) and continuous(rows[j-1],rows[j]):
                tail.append(rows[j]);j+=1
        observed=pulse+tail
        def is_valid_ref(r):return yes(r.get('reference_valid')) and number(r.get('ground_longitudinal_estimate_mps')) is not None and number(r.get('reference_timestamp_ns')) is not None
        valid_refs=[r for r in observed if is_valid_ref(r)]
        def reference(r):
            return dict(host_timestamp_ns=stamp(r),reference_timestamp_ns=int(r['reference_timestamp_ns']),
                longitudinal_estimate_mps=number(r.get('ground_longitudinal_estimate_mps')),
                reference_age_sec=number(r.get('reference_age_sec')),
                derivative_start_ns=int(r['reference_derivative_start_ns']) if r.get('reference_derivative_start_ns') not in (None,'') else None,
                derivative_end_ns=int(r['reference_derivative_end_ns']) if r.get('reference_derivative_end_ns') not in (None,'') else None)
        refs_by_stamp={int(r['reference_timestamp_ns']):r for r in valid_refs}
        distinct=sorted(refs_by_stamp)
        counts=dict(pulse_frames=len(pulse),action_BRAKE_low_pwm_frames=len(confirmed),
            action_BRAKE_neutral_tail_frames=len(tail),eligible_forward_pair_frames=sum(yes(r.get('eligible_forward_pair')) for r in observed),
            eligible_forward_pair_low_pwm_frames=sum(yes(r.get('eligible_forward_pair')) for r in pulse),
            esc_invalid_frames=sum(not yes(r.get('esc_valid')) for r in observed),
            esc_invalid_zero_frames=sum(not yes(r.get('esc_valid')) and number(r.get('esc_speed_mps'))==0 for r in observed),
            unknown_direction_frames=sum(not yes(r.get('direction_known')) for r in observed),
            reference_missing_frames=sum(number(r.get('reference_timestamp_ns')) is None for r in observed),
            reference_invalid_frames=sum(number(r.get('reference_timestamp_ns')) is not None and not is_valid_ref(r) for r in observed),
            below_forward_reference_speed_frames=sum(is_valid_ref(r) and number(r.get('ground_longitudinal_estimate_mps'))<cfg['minimum_forward_speed_mps'] for r in observed),
            negative_velocity_samples=sum((yes(r.get('esc_valid')) and yes(r.get('direction_known')) and (number(r.get('esc_speed_mps')) or 0)<0)
                or (is_valid_ref(r) and number(r.get('ground_longitudinal_estimate_mps'))<0) for r in observed),
            confirmed_esc_stopped_frames=sum(yes(r.get('esc_valid')) and number(r.get('esc_speed_mps'))==0
                and bool(integer(r.get('status_bits',0))&(1<<12)) for r in observed),
            distinct_matched_reference_samples=len(distinct),repeated_nearest_reference_matches=len(valid_refs)-len(distinct))
        span=(stamp(pulse[-1])-stamp(pulse[0]))*1e-9
        notes=['事件证据独立于严格统计窗口：低于中位 PWM 的连续脉冲内确有 ESC BRAKE；不使用串口控制专用 brake_active 位判断遥控刹车。',
            '以下是事件级质量计数，不是逐个候选窗口的精确拒绝归因；未降低一秒核心窗口及完整差分支持区间门槛。']
        if span<cfg['capability_window_sec']:notes.append('低 PWM 已观测跨度短于核心窗口时长，但刹车事件仍然保留。')
        if len(confirmed)<len(pulse):notes.append('脉冲包含 ESC 尚未报告 BRAKE 的帧；动作确认不一致不能直接解释为执行器延迟。')
        if tail:notes.append('后续有 PWM 已回中但 ESC 仍报告 BRAKE 的帧，单独计数，不能把整段都当作恒定制动输入。')
        if counts['esc_invalid_frames']:notes.append('存在无效 ESC 速度；其中无效零值不代表停稳。')
        if counts['unknown_direction_frames']:notes.append('存在方向未知帧，不进入前进性能窗口。')
        if counts['reference_missing_frames'] or counts['reference_invalid_frames']:notes.append('存在缺失或无效地速参考，不跨缺口补齐。')
        if counts['below_forward_reference_speed_frames']:notes.append('部分有效参考速度低于前进统计门槛，刹停尾段可能不满足严格窗口。')
        if counts['negative_velocity_samples']:notes.append('存在负速度样本；零速附近可能是参考噪声或漂移，不能单凭这些负值判定倒车。保留原值。')
        notes.append('核心窗口之外还需覆盖 LIO 居中差分支持区间；即使动作超过一秒，也可能跨入未确认动作、回中或低速帧。')
        events.append(dict(event_id=len(events)+1,evidence_only=True,
            start_ns=stamp(pulse[0]),end_ns=stamp(pulse[-1]),duration_sec=span,
            neutral_tail_end_ns=stamp(tail[-1]) if tail else None,
            first_BRAKE_ns=stamp(confirmed[0]),last_BRAKE_low_pwm_ns=stamp(confirmed[-1]),
            last_BRAKE_observed_ns=stamp(tail[-1]) if tail else stamp(confirmed[-1]),
            pwm_min_us=min(number(r['esc_pwm_us']) for r in pulse),pwm_max_us=max(number(r['esc_pwm_us']) for r in pulse),
            first_frame=endpoint(pulse[0]),last_low_pwm_frame=endpoint(pulse[-1]),counts=counts,
            first_valid_matched_reference=reference(refs_by_stamp[distinct[0]]) if distinct else None,
            last_valid_matched_reference=reference(refs_by_stamp[distinct[-1]]) if distinct else None,
            reference_observation_scope='nearest-scan matches from paired rows, including neutral BRAKE tail; duplicates counted; no boundary interpolation or continuous deceleration estimate',
            strict_window_explanation=notes,performance_or_stop_inferred=False))
    return events


def analyze_streams(streams,refs,doc,cfg):
    rows=streams['feedback'];quality=mark_feedback(rows,cfg)
    timed_rows=sorted(rows,key=lambda r:r['timestamp_ns'])
    imu,imu_quality=imu_series(streams['imu'],refs,timed_rows,doc,cfg)
    imu.sort(key=lambda r:r['timestamp_ns'])
    pair_rows(rows,refs,imu,cfg)
    segments=extract_segments(timed_rows,refs,imu,cfg,streams['rx_errors'])
    brake_events=extract_brake_events(rows,cfg)
    reasons=[]
    if not rows:reasons.append('缺少 rc_chassis_feedback 原始底盘遥测')
    if not refs:reasons.append('没有通过来源和质量门槛的独立 LiDAR/IMU 参考')
    if imu_quality['status']!='PASS':reasons.append('IMU 静止基线/姿态/连续性不足：'+imu_quality['reason'])
    if not segments:reasons.append('没有同时满足方向、地速、输入类别和完整时间窗口的观测分段')
    if streams['decode_errors']:reasons.append('存在无法解析的记录；完整性不能仅由已解析帧保证')
    failed=bool(streams['tx_messages'])
    if failed:reasons.append('只读会话发现 chassis_command_trace 消息，录制隔离合同失败')
    # Decode errors could conceal an invalid record inside an otherwise complete window.
    if failed or streams['decode_errors']:segments=[]
    status='FAIL' if failed else 'DEGRADED' if reasons else 'PASS'
    quality.update(tx_messages=streams['tx_messages'],rx_error_events=len(streams['rx_errors']),
        decode_errors=streams['decode_errors'],decoder_evidence=streams['decoder_evidence'],rx_errors=streams['rx_errors'],
        raw_feedback_frames=len(rows),eligible_forward_pairs=sum(r['eligible_forward_pair'] for r in rows))
    result=dict(model_status=status,reasons=reasons,quality=quality,imu_quality=imu_quality,brake_events=brake_events,
        coverage=dict(complete_windows=len(segments),complete_window_seconds=sum(s['duration_sec'] for s in segments),
            brake_events=len(brake_events),esc_action_BRAKE_frames=sum(r['esc_action']=='BRAKE' for r in rows),
            esc_action_BRAKE_low_pwm_frames=sum(r['esc_action']=='BRAKE' and r['pwm_region']=='below_neutral' for r in rows),
            esc_action_BRAKE_neutral_pwm_frames=sum(r['esc_action']=='BRAKE' and r['pwm_region']=='neutral' for r in rows),
            input_class_windows=dict(Counter(s['input_class'] for s in segments)),
            direction_windows=dict(Counter(s['direction'] for s in segments)),
            steady_windows=sum(abs(s['acceleration_mps2'])<=cfg['steady_acceleration_mps2'] for s in segments)),
        speed_bands=distributions(segments),brake_delay_sec=None,
        brake_delay_reason='LiDAR 速度为扫描时间上的居中差分；当前报告不具备独立验证的执行器/传感器延迟模型，不能把时间对齐或速度差分响应当作毫秒制动延迟。',
        physical_maximum_speed_mps=None,physical_maximum_acceleration_mps2=None,pid_optimum=None)
    return result,rows,segments

def write_csv(path,rows,columns):
    with Path(path).open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore');writer.writeheader()
        writer.writerows(clean(rows))

def svg_plot(rows):
    # Plain SVG has no plotting-library dependency and preserves gaps with separate paths.
    panels=[('实际 ESC PWM（微秒）','esc_pwm_us'),('ESC 轮速参考（m/s）','esc_speed_mps'),
            ('独立 LIO 纵向地速估计（m/s）','ground_longitudinal_estimate_mps'),('IMU 纵向加速度（m/s²）','imu_acceleration_x_mps2')]
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="760" viewBox="0 0 1000 760"><rect width="100%" height="100%" fill="white"/>']
    if not rows:return ''.join(svg)+ '<text x="40" y="60">No eligible telemetry / 无可绘制遥测</text></svg>'
    t0=min(r['timestamp_ns'] for r in rows);dt=max(1,max(r['timestamp_ns'] for r in rows)-t0)
    for k,(label,field) in enumerate(panels):
        top=25+180*k;values=[r.get(field) for r in rows if r.get(field) is not None and math.isfinite(r[field])]
        lo=min(values) if values else 0;hi=max(values) if values else 1;span=max(hi-lo,.1)
        svg.append(f'<text x="60" y="{top+15}" font-size="16">{html.escape(label)} [{lo:.3g}, {hi:.3g}]</text><path d="M60 {top+35} V{top+150} H970" fill="none" stroke="#888"/>')
        path=[];open_path=False
        for r in rows:
            v=r.get(field);ok=v is not None and math.isfinite(v) and r.get('timing_valid',False)
            if field=='esc_speed_mps':ok=ok and r['esc_valid']
            if not ok:open_path=False;continue
            x=60+910*(r['timestamp_ns']-t0)/dt;y=top+145-100*(v-lo)/span
            path.append(('L' if open_path else 'M')+f'{x:.2f},{y:.2f}');open_path=True
        svg.append('<path d="'+' '.join(path)+'" fill="none" stroke="#1466ad" stroke-width="1.3"/>')
    svg.append(f'<text x="60" y="750">Time since first host frame: 0 — {dt*1e-9:.2f} s</text></svg>')
    return ''.join(svg)

def write_report(analysis,summary,rows,segments):
    analysis.mkdir(parents=True,exist_ok=True)
    save_json(analysis/'summary.json',summary)
    write_csv(analysis/'time_series.csv',rows,TS_COLUMNS);write_csv(analysis/'segments.csv',segments,SEG_COLUMNS)
    (analysis/'telemetry.svg').write_text(svg_plot(rows),encoding='utf-8')
    status=summary.get('model_status','FAIL');bands=summary.get('speed_bands',[])
    reference_limit=summary.get('provenance',{}).get('resolved_analysis',{}).get('maximum_reference_pairing_sec',DEFAULTS['maximum_reference_pairing_sec'])
    table=''.join('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in [
        f"{b['speed_bin_low_mps']:.1f}–{b['speed_bin_high_mps']:.1f}",b['input_class'],b['direction'],b['windows'],
        f"{b['acceleration_p10_mps2']:.3f}",f"{b['acceleration_median_mps2']:.3f}",f"{b['acceleration_p90_mps2']:.3f}"] )+'</tr>' for b in bands)
    reasons=''.join('<li>'+html.escape(str(r))+'</li>' for r in summary.get('reasons',[])) or '<li>已生成符合本轮门槛的观测窗口；精度及物理极限未经认证。</li>'
    origin=min((int(r['timestamp_ns']) for r in rows),default=0)
    event_table=''
    for event in summary.get('brake_events',[]):
        c=event['counts']
        cells=[event['event_id'],f"{(event['start_ns']-origin)*1e-9:.3f}–{(event['end_ns']-origin)*1e-9:.3f}",
            f"{event['duration_sec']:.3f}",f"{event['pwm_min_us']:.0f}–{event['pwm_max_us']:.0f}",
            f"{c['action_BRAKE_low_pwm_frames']} / {c['action_BRAKE_neutral_tail_frames']}",
            c['eligible_forward_pair_frames'],f"{c['esc_invalid_frames']} / {c['esc_invalid_zero_frames']}",
            f"{c['reference_invalid_frames']} / {c['reference_missing_frames']}",
            ' '.join(event['strict_window_explanation'][2:])]
        event_table+='<tr>'+''.join('<td>'+html.escape(str(x))+'</td>' for x in cells)+'</tr>'
    body=f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>遥控整车响应证据报告</title>
<style>body{{font:16px/1.65 system-ui,sans-serif;max-width:1100px;margin:30px auto;padding:0 20px;color:#203040}}table{{border-collapse:collapse;width:100%}}td,th{{border:1px solid #ddd;padding:8px}}.note{{background:#eef3f6;padding:16px}}pre{{white-space:pre-wrap;overflow-wrap:anywhere}}img{{max-width:100%}}</style>
<h1>遥控整车响应证据报告</h1><p><strong>建模状态：{html.escape(status)}</strong>；录制完整性：{html.escape(summary.get('recording_integrity',{}).get('status','UNKNOWN'))}</p>
<p class="note">本报告只评价此次人工遥控工况与整车响应。独立 LiDAR/IMU 参考是未经精度标定的估计，PASS 表示方法与质量门槛通过，不代表地速真值。所有结果 evidence_only，不更新 GGV、latest、驾驶 profile 或 PID 参数。</p>
<h2>质量与覆盖</h2><ul>{reasons}</ul><p>合格完整窗口：{len(segments)}。无观测的速度/动作组合保持缺失，不补成零或物理极限。</p>
<h2>实际刹车事件（与严格统计窗口分开）</h2><p>检测到 {len(summary.get('brake_events',[]))} 段带 ESC BRAKE 证据的低 PWM 脉冲。没有合格的一秒制动窗口不等于没有刹车动作。时间以首帧主机收包为零点；事件端点、原始绝对时间和有效参考匹配见 summary.json。参考是已有配对行的最近扫描估计，重复匹配单独计数，不是事件边界的独立采样，也不计算制动极限、停稳或执行器延迟。</p>
<table><tr><th>事件</th><th>低 PWM 起止 s</th><th>跨度 s</th><th>PWM µs</th><th>BRAKE 低 PWM／中位尾段帧</th><th>合格前进配对帧</th><th>ESC 无效／无效零</th><th>参考无效／缺失</th><th>事件质量与窗口边界说明（非精确逐窗归因）</th></tr>{event_table}</table>
<h2>按窗口平均速度分档的观测分布</h2><p>只计前进且方向已知、输入与独立参考均有效的完整窗口。跨速度档加减速窗口保留，CSV 明确列出最低/最高速度、窗口时长及跨档标记；加速度是该速度范围的平均响应，不是某个局部速度点的极限。coast 为中位 PWM 且 ESC NEUTRAL；低于中位 PWM 只有同时收到 BRAKE 才标为制动。</p>
<table><tr><th>速度区间 m/s</th><th>输入</th><th>方向</th><th>窗口数</th><th>加速度 P10</th><th>中位数</th><th>P90（m/s²）</th></tr>{table}</table>
<h2>时间序列</h2><p>断线代表无效或时间不确定，不跨缺口插值。</p><img src="telemetry.svg" alt="PWM、轮速参考、LIO地速估计与IMU响应">
<h2>时间与方法边界</h2><p>header 与 rx_steady_time_ns 是主机收包时间。同批串口帧可能同时间戳，完整保留但排除出动力学配对；dt_ms 不能重建绝对 MCU 时间。同帧 PWM/ESC 字段对齐不代表 ESC 内部采样同步。LIO 使用真实扫描时间，最近参考配对容许最多 ±{reference_limit:.3f} 秒的时间偏差（逐帧实际偏差见 reference_age_sec），不插值；居中速度差分支持区间另写入 CSV，二者均不等于瞬时同步或毫秒级制动延迟。反向和方向未知帧不进入前进分档。</p>
<p>IMU 在原始姿态基础上去重力、旋转到车体并扣除角加速度/离心杆臂项；零偏需要完整初始静止窗口。失败时保留质量报告，不输出完整模型。每个性能窗口包含完整参考导数支持区间，所有传感器缺口和无效样本均会使窗口拒绝。</p>
<h2>可追溯文件</h2><p><a href="summary.json">结构化摘要（配置、来源 SHA 与质量明细）</a> · <a href="time_series.csv">逐帧时间序列</a> · <a href="segments.csv">完整窗口</a></p>
<details><summary>来源与限制</summary><pre>{html.escape(json.dumps(clean(summary.get('provenance',{})),ensure_ascii=False,indent=2))}</pre></details></html>'''
    (analysis/'report.html').write_text(body,encoding='utf-8')

def run_lio(episode, config_path, log):
    """Run only this checkout's helper, independently of the Episode and caller's cwd."""
    source = Path(__file__).resolve(strict=True)
    root = source.parents[2]
    helper = root / 'tools/dynamics/manual_model_lio.py'
    if (source != root / 'tools/dynamics/manual_model.py'
            or Path(os.environ.get('AUTORACER_PRODUCT_ROOT', root)).resolve() != root
            or not (root / 'AutoRacer').is_file()):
        raise ValueError('Manual analysis must run from the current AutoRacer product')
    if not helper.is_file() or helper.is_symlink():
        raise ValueError('Product LIO helper missing or linked')
    env = dict(os.environ, AUTORACER_PRODUCT_ROOT=str(root))
    env.pop('_MANUAL_LIO_ENV', None)
    return subprocess.run(
        [sys.executable, '-I', '-B', str(helper), '--episode', str(episode), '--config', str(config_path)],
        cwd=root, stdout=log, stderr=subprocess.STDOUT, env=env,
    ).returncode


def run(episode,config_path,skip_lio=False):
    analysis=episode/'analysis';analysis.mkdir(parents=True,exist_ok=True)
    summary=dict(schema_version=1,evidence_only=True,auto_apply_permitted=False,model_status='FAIL',reasons=[],
        recording_integrity={'status':'NOT_VERIFIED'},provenance={'method_version':VERSION,'script_sha256':digest(__file__)})
    rows=[];segments=[];seal=None
    try:
        doc,cfg=configuration(config_path)
        summary['provenance'].update(config_sha256=digest(config_path),resolved_analysis=cfg,vehicle_geometry=doc.get('vehicle',{}),
            time_contract='host reception stamps; no MCU/ESC internal sample timestamps',reference_label='independent estimate, not ground truth')
        seal=verify_seal(episode);summary['recording_integrity']=seal
        streams=read_bag(episode/'raw/rosbag2')
        summary['provenance']['topic_types']=streams['topic_types']
        refs=[];lio=dict(status='SKIPPED',reason='explicit --skip-lio; quality review only')
        if not skip_lio and not streams['tx_messages']:
            try:
                if not (analysis/'lio_result.json').exists():
                    with (analysis/'lio_cli.log').open('w',encoding='utf-8') as log:
                        code = run_lio(episode, config_path, log)
                    summary['provenance']['lio_exit_code']=code
                    if code and not (analysis/'lio_result.json').is_file():
                        raise RuntimeError(f'LIO startup failed with exit {code}, see analysis/lio_cli.log')
                refs,lio=load_reference(analysis,seal['raw_files'],config_path)
            except Exception as exc:lio=dict(status='FAIL',reason=f'{type(exc).__name__}: {exc}')
        result,rows,segments=analyze_streams(streams,refs,doc,cfg);summary.update(result);summary['lio']=lio
        if skip_lio:summary['reasons'].append('显式 --skip-lio：仅质量复核，不生成地速模型')
        if lio['status']!='PASS':summary['reasons'].append('LIO：'+str(lio.get('reason','未通过')))
        summary['provenance']['lio_result_sha256']=digest(analysis/'lio_result.json') if (analysis/'lio_result.json').exists() else None
    except Exception as exc:
        summary.update(model_status='FAIL',reasons=[f'{type(exc).__name__}: {exc}'])
    finally:
        if seal:
            changed=[x['path'] for x in seal['raw_files'] if not (episode/x['path']).is_file() or digest(episode/x['path'])!=x['actual_sha256']]
            summary['recording_integrity']['raw_unchanged_after_analysis']=not changed
            if changed:summary.update(model_status='FAIL',reasons=summary['reasons']+['raw changed during analysis: '+str(changed)])
        write_report(analysis,summary,rows,segments)
    return {'PASS':0,'DEGRADED':2,'FAIL':1}[summary['model_status']]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episode',type=Path,required=True);parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--skip-lio',action='store_true',help='Quality-only review; always degraded, never substitutes wheel speed as ground reference')
    args=parser.parse_args();code=run(args.episode.resolve(),args.config.resolve(),args.skip_lio)
    print(json.dumps({'exit_code':code,'report':str(args.episode.resolve()/'analysis/report.html')},ensure_ascii=False));return code

if __name__=='__main__':sys.exit(main())
