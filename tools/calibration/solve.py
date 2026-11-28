"""Fixed-intrinsics camera-pair bundle adjustment; never controls hardware.

T_head_camera maps wrist-camera points into head optical coordinates. Training
uses both cameras' pixels with one latent marker pose per synchronized frame.
Whole held-out positions are never passed to the optimizer.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np

from bright2.core.calibration import MARKER_POINTS
from bright2.core.calibration import estimate_marker
from bright2.core.calibration import model
from bright2.core.calibration import pose_delta
from bright2.core.calibration import projection_error
from bright2.core.calibration import assess
from bright2.core.frames import rigid
from bright2.adapters.ex001.frame_capture import project
from bright2.core.calibration import mean_pose
from bright2.core.calibration import transform


def encode(pose):
    import cv2
    return np.r_[cv2.Rodrigues(pose[:3,:3])[0].ravel(), pose[:3,3]]


def decode(vector):
    import cv2
    return transform(cv2.Rodrigues(np.asarray(vector[:3]))[0], vector[3:6])


def fit_pair(records, side):
    from scipy.optimize import least_squares
    from scipy.sparse import lil_matrix
    training = [r for r in records if r['role'] == 'fit' and side in r['poses']]
    if len({r['position'] for r in training}) < 6:
        raise ValueError(f'{side}: require at least six fitting positions')
    initial = mean_pose([r['poses']['head'] @ np.linalg.inv(r['poses'][side]) for r in training])
    # Optimize head->camera to avoid repeated inverses in residual evaluations.
    x0 = np.concatenate([encode(np.linalg.inv(initial))] + [encode(r['poses']['head']) for r in training])
    counts = Counter(r['position'] for r in training)
    weights = [np.sqrt(len(training)/len(counts)/counts[r['position']]) for r in training]
    sparsity = lil_matrix((16*len(training), len(x0)), dtype=int)
    for i in range(len(training)):
        sparsity[16*i:16*i+16, 6+6*i:12+6*i] = 1
        sparsity[16*i+8:16*i+16, :6] = 1
    def residual(x):
        camera_head = decode(x[:6])
        values = []
        for i,r in enumerate(training):
            head_marker = decode(x[6+6*i:12+6*i])
            for name,pose in (('head',head_marker),(side,camera_head@head_marker)):
                points = MARKER_POINTS@pose[:3,:3].T+pose[:3,3]
                predicted = project(points,*model(r['data']['views'][name]))
                if predicted is None:
                    values.extend(np.full(8,1e4 + max(0.,-float(points[:,2].min()))*1e4))
                else:
                    values.extend(((predicted-r['corners'][name])*weights[i]).ravel())
        return np.array(values)
    result = least_squares(residual,x0,jac_sparsity=sparsity.tocsr(),loss='soft_l1',f_scale=1.,
                           x_scale='jac',ftol=1e-9,xtol=1e-9,gtol=1e-8,max_nfev=500)
    if not result.success or not np.isfinite(result.x).all():
        raise RuntimeError(f'{side}: optimization did not converge: {result.message}')
    fitted = np.linalg.inv(decode(result.x[:6]))
    rigid(fitted)
    for i,r in enumerate(training):
        pose=decode(result.x[6+6*i:12+6*i])
        for name,p in (('head',pose),(side,np.linalg.inv(fitted)@pose)):
            if project(MARKER_POINTS@p[:3,:3].T+p[:3,3],*model(r['data']['views'][name])) is None:
                raise ValueError('fitted marker behind a camera')
    return fitted, {'converged':True,'nfev':result.nfev,'cost':float(result.cost),
                    'fit_positions':sorted(counts),'fit_frames':len(training),
                    'initial_to_fitted':pose_delta(initial,fitted),
                    'weighted_joint_coordinate_rmse_px':float(np.sqrt(np.mean(residual(result.x)**2)))}


def safe_path(root, relative):
    path=(root/relative).resolve()
    if not path.is_relative_to(root.resolve()):
        raise ValueError('sample path escapes session')
    return path


def record_from_snapshot(folder, data, position, role, eligible):
    record={'folder':str(folder),'position':position,'role':role,'data':data,
            'corners':{},'poses':{},'fit_errors':{},'rejected':{}}
    for name in ('head','left','right'):
        if name != 'head' and not eligible.get(name):
            continue
        view=data['views'][name]
        if not view['marker_id_0_detected']:
            record['rejected'][name]='marker not visible';continue
        corners=np.asarray(view['observed_corners_px'],dtype=float)
        if corners.shape!=(4,2) or not np.isfinite(corners).all():
            record['rejected'][name]='invalid corners';continue
        try:
            candidates=estimate_marker(corners,*model(view))
        except ValueError as exc:
            record['rejected'][name]=str(exc);continue
        record['fit_errors'][name]=[e for e,_ in candidates]
        if candidates[0][0]>1.5:
            record['rejected'][name]='independent marker reprojection >1.5 px';continue
        record['corners'][name]=corners
        record['poses'][name]=candidates[0][1]
    return record


def load_session(root):
    blob=(root/'session.json').read_bytes();session=json.loads(blob)
    if session['status']!='closed' or session['purpose']!='static_camera_pairs':
        raise ValueError('require a closed static_camera_pairs session')
    if session['marker']!={'dictionary':'DICT_4X4_50','id':0,'size_m':.05}:
        raise ValueError('only the recorded 50 mm ID 0 marker is supported')
    reference_path=safe_path(root,session['reference_frame'])/'frames.json'
    reference=json.loads(reference_path.read_text())
    records=[];rejected=[];previous=None;hashes={}
    for position in session['positions']:
        if position['excluded'] or position['status']!='complete':continue
        if position['role'] not in ('fit','validation'):raise ValueError('unknown position role')
        batch=[]
        for frame in position['frames']:
            if frame['status']!='recorded':continue
            folder=safe_path(root,frame['path']);raw=(folder/'frames.json').read_bytes()
            hashes[frame['path']]=hashlib.sha256(raw).hexdigest()
            data=json.loads(raw);quality,stamps=assess(data,reference,previous)
            if quality['reasons']:
                rejected.append({'path':frame['path'],'reasons':quality['reasons']});continue
            previous=stamps
            eligible={s:quality['valid_pairs'][s] and frame['valid_pairs'][s] for s in ('left','right')}
            r=record_from_snapshot(folder,data,position['index'],position['role'],eligible)
            if r['rejected']:rejected.append({'path':frame['path'],'reasons':r['rejected']})
            if 'head' in r['poses']:batch.append(r)
        for side in ('left','right'):
            if sum(side in r['poses'] for r in batch)<session['min_valid']:
                for r in batch:r['poses'].pop(side,None)
                rejected.append({'position':position['index'],'side':side,'reason':'too few usable frames'})
        records.extend(r for r in batch if len(r['poses'])>1)
    return records,reference,{'session_sha256':hashlib.sha256(blob).hexdigest(),
                              'snapshot_sha256':hashes,'rejected':rejected}


def summarize(values):
    a=np.asarray(values,dtype=float)
    if not len(a):return None
    return {'mean':float(np.mean(a)),'median':float(np.median(a)),
            'p95':float(np.percentile(a,95)),'max':float(np.max(a))}


def evaluate(records,side,fitted):
    rows=[]
    for r in records:
        if side not in r['poses']:continue
        head=r['poses']['head'];wrist=r['poses'][side]
        error,predicted=projection_error(np.linalg.inv(fitted)@head,r['corners'][side],r['data']['views'][side])
        reverse,_=projection_error(fitted@wrist,r['corners']['head'],r['data']['views']['head'])
        legacy=np.array(r['data']['T_head_frame'][side+'_camera'])
        old_error,_=projection_error(np.linalg.inv(legacy)@head,r['corners'][side],r['data']['views'][side])
        rows.append({'position':r['position'],'role':r['role'],
                     'frame':str(Path(r['folder']).parent.name+'/'+Path(r['folder']).name),
                     'head_to_wrist_rmse_px':error,'wrist_to_head_rmse_px':reverse,
                     'legacy_head_to_wrist_rmse_px':old_error,
                     'center_disagreement_mm':float(np.linalg.norm((fitted@wrist)[:3,3]-head[:3,3])*1000),
                     'predicted_corners_px':predicted.tolist(),
                     'head_marker_xyz_m':head[:3,3].tolist(),
                     'wrist_marker_in_head_xyz_m':(fitted@wrist)[:3,3].tolist()})
    metrics={}
    for role in ('fit','validation'):
        selected=[r for r in rows if r['role']==role]
        metrics[role]={'positions':sorted({r['position'] for r in selected}),'frames':len(selected)}
        for key in ('head_to_wrist_rmse_px','wrist_to_head_rmse_px','legacy_head_to_wrist_rmse_px','center_disagreement_mm'):
            metrics[role][key]=summarize([r[key] for r in selected])
    return {'metrics':metrics,'frames':rows}


def save_overlays(records,side,fitted,output):
    import cv2
    positions=sorted({r['position'] for r in records if r['role']=='validation' and side in r['poses']})
    for position in positions:
        candidates=[r for r in records if r['position']==position and side in r['poses']]
        r=max(candidates,key=lambda r:projection_error(np.linalg.inv(fitted)@r['poses']['head'],r['corners'][side],r['data']['views'][side])[0])
        image=cv2.imread(str(Path(r['folder'])/f'{side}.jpg'))
        if image is None:continue
        error,pred=projection_error(np.linalg.inv(fitted)@r['poses']['head'],r['corners'][side],r['data']['views'][side])
        for pts,color in ((pred,(255,255,0)),(r['corners'][side],(0,255,0))):
            cv2.polylines(image,[pts.round().astype(np.int32)],True,color,1,cv2.LINE_AA)
        cv2.rectangle(image,(0,0),(640,48),(0,0,0),-1)
        cv2.putText(image,f'{side} held-out position {position} | worst frame {error:.2f}px',(8,18),cv2.FONT_HERSHEY_SIMPLEX,.47,(255,255,255),1)
        cv2.putText(image,'cyan=prediction green=observed | NO MOTION',(8,38),cv2.FONT_HERSHEY_SIMPLEX,.47,(255,255,255),1)
        cv2.imwrite(str(output/f'{side}_position-{position:03d}.jpg'),image)


def robot_mapping_candidate(old_frames,side,fitted):
    old_link=rigid(old_frames[side+'_link6'])
    neutral_link=np.linalg.inv(rigid(old_frames[side+'_neutral']))@old_link
    link_camera=np.linalg.inv(old_link)@rigid(old_frames[side+'_camera'])
    return {
        'status':'requires_independent_hand_eye_tcp_and_command_frame_validation',
        'T_link6_camera_assumed':link_camera.tolist(),
        'T_link6_tcp_assumed':(np.linalg.inv(old_link)@rigid(old_frames[side+'_tcp'])).tolist(),
        'T_head_neutral_candidate':(rigid(fitted)@np.linalg.inv(link_camera)@np.linalg.inv(neutral_link)).tolist(),
        'T_neutral_link6_at_calibration':neutral_link.tolist(),
        'assumption':'Reuses the unverified manufacturer hand-eye/TCP encoded in the reference snapshot.',
        'executable':False}


def solve(session_path, output):
    records,reference,provenance=load_session(session_path)
    report={'schema_version':1,'status':'static_camera_pairs_candidate','motion_authorized':False,
            'transform_convention':'T_head_camera maps camera xyz into head optical xyz; meters',
            'marker':{'dictionary':'DICT_4X4_50','id':0,'size_m':.05},
            'method':'fixed intrinsics; separate left/right sparse bundle adjustment, soft_l1 1px; per-position balanced training only',
            'reference_snapshot':reference,'provenance':provenance,'pairs':{},
            'limitations':['Only the recorded arm/head configuration and sampled volume have been checked.',
                           'Monocular marker-center agreement is not external ground-truth accuracy.',
                           'No hand-eye/TCP/controller calibration, motion or automatic application.']}
    for side in ('left','right'):
        print(f'Solving {side} ...',flush=True)
        fitted,optimizer=fit_pair(records,side)
        evaluation=evaluate(records,side,fitted)
        train=[r for r in records if r['role']=='fit' and side in r['poses']]
        centers=np.array([r['poses']['head'][:3,3] for r in train])
        report['pairs'][side]={'T_head_camera':fitted.tolist(),'optimizer':optimizer,**evaluation,
             'training_marker_center_min_m':centers.min(axis=0).tolist(),
             'training_marker_center_max_m':centers.max(axis=0).tolist(),
             'difference_from_legacy':pose_delta(np.array(reference['T_head_frame'][side+'_camera']),fitted)}
        report['pairs'][side]['robot_mapping_candidate']=robot_mapping_candidate(reference['T_head_frame'],side,fitted)
    report['T_right_camera_left_camera']=(np.linalg.inv(np.array(report['pairs']['right']['T_head_camera']))@np.array(report['pairs']['left']['T_head_camera'])).tolist()
    output.mkdir(parents=True,exist_ok=False)
    (output/'solution.json').write_text(json.dumps(report,indent=2)+'\n')
    for side in ('left','right'):
        save_overlays(records,side,np.array(report['pairs'][side]['T_head_camera']),output)
    print(json.dumps({'status':report['status'],'rejections':provenance['rejected'],
                     'pairs':{s:{'optimizer':p['optimizer'],'metrics':p['metrics']} for s,p in report['pairs'].items()}},indent=2))
    return report


def check(solution, snapshot, output):
    blob=solution.read_bytes();report=json.loads(blob)
    if report.get('status')!='static_camera_pairs_candidate':raise ValueError('unsupported solution')
    data=json.loads((snapshot/'frames.json').read_text())
    quality,_=assess(data,report['reference_snapshot'],None)
    result={'status':'read_only_frozen_solution_check','motion_authorized':False,
            'solution_sha256':hashlib.sha256(blob).hexdigest(),'quality':quality,'pairs':{}}
    if quality['reasons']:
        result['status']='incompatible_robot_or_camera_configuration'
    else:
        r=record_from_snapshot(snapshot,data,1,'validation',quality['valid_pairs'])
        result['rejected']=r['rejected']
        if 'head' in r['poses']:
            for side in ('left','right'):
                if side not in r['poses']:continue
                fitted=rigid(report['pairs'][side]['T_head_camera'])
                result['pairs'][side]=evaluate([r],side,fitted)['frames'][0]
    output.mkdir(parents=True,exist_ok=False)
    (output/'check.json').write_text(json.dumps(result,indent=2)+'\n')
    if not quality['reasons'] and 'head' in r['poses']:
        for side in result['pairs']:
            save_overlays([r],side,np.array(report['pairs'][side]['T_head_camera']),output)
    print(json.dumps(result,indent=2))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest='command',required=True)
    fit=sub.add_parser('fit');fit.add_argument('--session',type=Path,required=True);fit.add_argument('--output',type=Path,required=True)
    test=sub.add_parser('check');test.add_argument('--solution',type=Path,required=True);test.add_argument('--snapshot',type=Path,required=True);test.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if args.command=='fit':solve(args.session,args.output)
    else:check(args.solution,args.snapshot,args.output)


if __name__=='__main__':main()
