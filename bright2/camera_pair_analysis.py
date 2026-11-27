"""Offline common-marker camera-pair measurement; never changes calibration.

Uses independently detected 50mm ID 0 corners in each camera. Wrist fisheye
corners are unprojected before IPPE; errors are evaluated in original pixels.
Results describe the sampled arm configuration, not a new hand-eye calibration.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from .inspect_frames import project
from .table_calibration import mean_pose, transform

MARKER_POINTS = np.array([[-.025,.025,0],[.025,.025,0],[.025,-.025,0],[-.025,-.025,0]])


def estimate_marker(corners, k, d, model):
    import cv2
    corners = np.asarray(corners, dtype=np.float64).reshape(4,1,2)
    if model == "fisheye":
        normalized = cv2.fisheye.undistortPoints(corners,k,d.reshape(4,1))
    elif model == "pinhole":
        normalized = cv2.undistortPoints(corners,k,d)
    else:
        raise ValueError("unsupported lens model")
    result = cv2.solvePnPGeneric(MARKER_POINTS,normalized,np.eye(3),None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for rvec,tvec in zip(result[1],result[2]):
        r = cv2.Rodrigues(rvec)[0]
        t = tvec.reshape(3)
        points = MARKER_POINTS @ r.T + t
        if (points[:,2] <= 0).any() or np.dot(r[:,2],t) >= 0:
            continue
        predicted = project(points,k,d,model)
        error = float(np.sqrt(np.mean(np.sum((predicted-corners.reshape(4,2))**2,axis=1))))
        candidates.append((error,transform(r,t)))
    if not candidates:
        raise ValueError("no positive-depth front-facing pose")
    return sorted(candidates,key=lambda item:item[0])


def pose_delta(a,b):
    import cv2
    return {"translation_mm":float(np.linalg.norm(a[:3,3]-b[:3,3])*1000),
            "rotation_deg":float(np.rad2deg(np.linalg.norm(cv2.Rodrigues(a[:3,:3].T@b[:3,:3])[0])))}


def detect(image):
    import cv2
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),params)
    corners,ids,_ = detector.detectMarkers(image)
    indices = [] if ids is None else np.flatnonzero(ids.flatten()==0)
    if len(indices)!=1:
        raise ValueError("exactly one ID 0 marker must be independently detected")
    return corners[int(indices[0])].reshape(4,2).astype(float)


def model(view):
    return np.array(view["K"],dtype=float),np.array(view["D"],dtype=float),view["model"]


def projection_error(camera_marker,corners,view):
    p = MARKER_POINTS @ camera_marker[:3,:3].T + camera_marker[:3,3]
    predicted = project(p,*model(view))
    if predicted is None:
        raise ValueError("marker projected behind camera")
    return float(np.sqrt(np.mean(np.sum((predicted-corners)**2,axis=1)))),predicted


def analyze(folders):
    import cv2
    records = []
    for folder in folders:
        data = json.loads((folder/"frames.json").read_text())
        if max(view["skew_ms"] for view in data["views"].values())>.08*1000:
            raise ValueError("unsynchronized snapshot")
        record = {"folder":str(folder),"stamp":data["stamp"],"data":data,"corners":{},"poses":{},"errors":{}}
        for name in ("head","left","right"):
            corners = detect(cv2.imread(str(folder/f"{name}.jpg")))
            candidates = estimate_marker(corners,*model(data["views"][name]))
            if candidates[0][0]>1.5:
                raise ValueError(f"excessive marker fit error: {name}")
            record["corners"][name]=corners
            record["poses"][name]=candidates[0][1]
            record["errors"][name]=[error for error,_ in candidates]
        records.append(record)
    if len(records)<6:
        raise ValueError("at least six common-marker snapshots required")
    split=len(records)//2
    report={"status":"measured_camera_pairs_at_sampled_arm_pose", "motion_authorized":False,
            "marker":{"dictionary":"DICT_4X4_50","id":0,"size_m":.05},
            "training_count":split,"held_out_count":len(records)-split,
            "samples":[{"folder":r["folder"],"stamp":r["stamp"],"fit_candidate_errors_px":r["errors"],
                        "T_camera_marker":{name:t.tolist() for name,t in r["poses"].items()},
                        "corners_px":{name:c.tolist() for name,c in r["corners"].items()}} for r in records],
            "pairs":{},"limitations":["one held-marker placement and approximately fixed arm poses",
                "held-out repeated frames test repeatability, not spatial generalization",
                "single-marker planar pose ambiguity and physical size error remain",
                "does not validate TCP or identify the hand-eye/baseline error source",
                "no original calibration is overwritten and no motion interface consumes this result"]}
    for side in ("left","right"):
        measured=[r["poses"]["head"]@np.linalg.inv(r["poses"][side]) for r in records]
        candidate=mean_pose(measured[:split])
        legacy_errors=[]
        candidate_errors=[]
        deltas=[]
        for r,t in zip(records,measured):
            legacy=np.array(r["data"]["T_head_frame"][f"{side}_camera"])
            legacy_errors.append(projection_error(np.linalg.inv(legacy)@r["poses"]["head"],r["corners"][side],r["data"]["views"][side])[0])
            candidate_errors.append(projection_error(np.linalg.inv(candidate)@r["poses"]["head"],r["corners"][side],r["data"]["views"][side])[0])
            deltas.append(pose_delta(candidate,t))
        legacy=np.array(records[-1]["data"]["T_head_frame"][f"{side}_camera"])
        report["pairs"][side]={"T_head_wrist_measured":candidate.tolist(),
            "T_head_wrist_legacy":legacy.tolist(),"difference_from_legacy":pose_delta(legacy,candidate),
            "legacy_corner_rmse_px":legacy_errors,"measured_corner_rmse_px":candidate_errors,
            "held_out_rmse_px_mean":float(np.mean(candidate_errors[split:])),
            "held_out_rmse_px_max":max(candidate_errors[split:]),
            "translation_repeatability_std_mm":(np.std([p[:3,3] for p in measured],axis=0)*1000).tolist(),
            "max_sample_rotation_difference_deg":max(d["rotation_deg"] for d in deltas),
            "head_marker_position_span_m":np.ptp([r["poses"]["head"][:3,3] for r in records],axis=0).tolist()}
    return report,records


def draw(report,records,output):
    import cv2
    r=records[-1]
    for side in ("left","right"):
        image=cv2.imread(str(Path(r["folder"])/f"{side}.jpg"))
        view=r["data"]["views"][side]
        pair=report["pairs"][side]
        for key,color in (("T_head_wrist_legacy",(0,0,255)),("T_head_wrist_measured",(255,255,0))):
            _,predicted=projection_error(np.linalg.inv(np.array(pair[key]))@r["poses"]["head"],r["corners"][side],view)
            cv2.polylines(image,[predicted.round().astype(np.int32)],True,color,2,cv2.LINE_AA)
        cv2.polylines(image,[r["corners"][side].round().astype(np.int32)],True,(0,255,0),1,cv2.LINE_AA)
        cv2.rectangle(image,(0,0),(640,45),(0,0,0),-1)
        cv2.putText(image,f"{side} | red=legacy cyan=measured green=detected",(8,18),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA)
        cv2.putText(image,"SAMPLED ARM POSE ONLY / NOT APPLIED TO ROBOT",(8,36),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA)
        cv2.imwrite(str(output/f"{side}_comparison.jpg"),image)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshots",nargs='+',type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    report,records=analyze(args.snapshots)
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/"camera_pairs.json").write_text(json.dumps(report,indent=2)+"\n")
    draw(report,records,args.output)
    print(json.dumps({"status":report["status"],"pairs":{name:{k:v for k,v in p.items()
        if k in ("difference_from_legacy","held_out_rmse_px_mean","held_out_rmse_px_max","translation_repeatability_std_mm","max_sample_rotation_difference_deg")}
        for name,p in report["pairs"].items()}},indent=2))


if __name__=='__main__':
    main()
