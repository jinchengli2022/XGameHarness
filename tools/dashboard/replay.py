"""Stage evidence shared by the live view and the historical player."""
import hashlib
import json
from pathlib import Path

import numpy as np

from tools.dashboard.geometry import Model, basis, point


def read(path, default=None):
    try:
        return json.loads(path.read_bytes())
    except (OSError, ValueError):
        return default


def records(path):
    if path.is_file():
        with path.open() as stream:
            for line in stream:
                try:
                    item = json.loads(line)
                    if isinstance(item,dict):
                        yield item
                except ValueError:
                    continue  # A concurrent append may still be incomplete.


def phase_folders(folder):
    """Keep the Case 4 workflow and its two sibling records together."""
    folders = [folder]
    meta = read(folder / "run.json", {})
    if meta.get("case") == 4 and meta.get("phase_records"):
        for suffix in ("flip", "game"):
            child = folder.with_name(folder.name + "-" + suffix)
            if child.is_dir() and not child.is_symlink():
                folders.append(child)
    return folders


def observation(data, cal_id, camera):
    if data.get("depth_verified") is not True or data.get("calibration_id") != cal_id:
        return None
    kind = data.get("object")
    cup = kind == "dice_cup" or data.get("cup_center_camera_m") is not None or data.get("result_type") in ("pose", "cup_geometry")
    if not cup and kind != "white_die" and data.get("result_type") != "center":
        return None
    pos = data.get("cup_center_camera_m") if cup else data.get("center_camera_m")
    if pos is None or not data.get("timestamp_ms"):
        return None
    obj = dict(base=point(camera, pos), stamp=data["timestamp_ms"]/1000, source="阶段定位")
    axis = data.get("cup_opening_direction_camera")
    if axis is not None:
        obj["axis"] = (camera[:3,:3] @ axis).tolist()
    matrix = data.get("matrix_camera") or data.get("object_frames", {}).get("head_camera", {}).get("matrix")
    if cup and matrix is not None:
        obj["matrix"] = (camera @ matrix).tolist()
    return ("cup" if cup else "die"), obj


def object_in_view(obj, view):
    result = dict(point=point(view, obj["base"]), stamp=obj["stamp"], source=obj["source"])
    if "axis" in obj:
        result["axis"] = (view[:3,:3] @ obj["axis"]).tolist()
    if "matrix" in obj:
        result["matrix"] = (view @ obj["matrix"]).tolist()
    return result


def targets(stage, model, q, view):
    items = []
    poses = stage.get("poses", [])
    geo = stage.get("geometry") or {}
    for i, pose in enumerate(poses):
        # Older candidates keep a compact heading marker. The current pair is drawn in full.
        for key in ("entry","closing"):
            items.append(dict(role=pose["role"], sequence=i, tip=key, arm=pose["arm"], attempt=pose.get("attempt"),
                              angle_deg=pose["angle_deg"], ghost=i < len(poses)-1 or bool(geo.get("target_tcp_base")),
                              matrix=(view @ pose[key]).tolist()))
    for key, role in (("entry_tcp_base","entry"), ("target_tcp_base","planned")):
        if geo.get(key) is not None:
            items.append(dict(role=role, arm=geo.get("arm"), matrix=(view @ geo[key]).tolist()))
    target = stage.get("target")
    if target and not (poses or items) and model is not None:
        items.extend(dict(t, role=target.get("status","requested")) for t in model.targets(target,q,view))
    return items


DETAILS = ("plan_id", "artifact", "observation_id", "gripper_status", "motion_complete", "dice")
GEOMETRY = ("entry_tcp_base", "target_tcp_base", "arm", "die_base_m")


def legacy_events(folder):
    # docker cp preserves whole-second request mtimes. Break ties by stage order.
    order = ("die", "locate", "center-plan", "center", "open", "regrasp-plan", "regrasp",
             "close", "release", "home-plan", "home-execute", "lift-plan", "lift", "plan",
             "approach", "cover", "shake", "image", "read")
    if folder.name.startswith("reveal-"):
        order = ("plan", "reveal-plan", "lift", "die", "image", "read", "replace-plan", "replace")
    def key(path):
        suffix = path.stem.removeprefix(folder.name+"-")
        rank = order.index(suffix) if suffix in order else len(order)
        if folder.name.startswith("grasp-") and suffix == "close":
            rank = len(order)
        return path.stat().st_mtime, rank, path.name
    latest = read(folder/"activity.json",{})
    for path in sorted((folder/"requests").glob("*.json"), key=key):
        r = read(path,{})
        if not r.get("capability"):
            continue
        data = r.get("data") or {}
        e = dict(time=path.stat().st_mtime, step=r["capability"], phase=r.get("status"),
                 request=r.get("request_id"), error=r.get("error"), details={k:data[k] for k in DETAILS if k in data})
        if (latest.get("request")==e["request"] and e["step"].startswith("motion.plan_")
                and latest.get("target")):
            e["target"] = latest["target"]
        if e["step"] == "perception.recognize_dice" and e["phase"] == "observed":
            e["dice_result"] = {k: v for k, v in data.items() if k != "annotated_image_base64"}
        if e["step"] == "perception.locate_object" and e["phase"] == "observed":
            e["observation"] = data
        if e["phase"] == "planned":
            summary = data.get("summary",{})
            e["geometry"] = {k:summary[k] for k in GEOMETRY if k in summary}
            if "home_body" in summary:
                e["target"] = dict(frame="home",body=summary["home_body"],status="planned")
        yield e


def recorded_frames(folder, model):
    frames = []
    view = None
    for row in records(folder/"joints.jsonl"):
        if model is None:
            break
        try:
            view, _, arms = model.sample(row["joints"],view)
            stamp = float(row["time"])
        except (KeyError, TypeError, ValueError):
            continue
        frames.append(dict(time=stamp, arms=arms, mode=row.get("mode"), ready=row.get("ready"),
                           view=view, joints=row["joints"]))
    return frames


def plan_frames(folder, model, events):
    """Sample a saved plan on its own time axis, within its recorded event interval."""
    frames = []
    view = None
    for i, event in enumerate(events):
        if event.get("phase") != "planned":
            continue
        artifact = Path(event.get("details",{}).get("artifact") or ".")
        if len(artifact.parts) != 2 or artifact.parts[0] != "plans" or artifact.suffix != ".json":
            continue
        plan = read(folder/artifact, {})
        trajectory = plan.get("trajectory",{})
        pts = trajectory.get("points",[])
        if not pts:
            continue
        stop = next((e["time"] for e in events[i+1:] if e.get("phase") != "running"), event["time"])
        start = next((e["time"] for e in events[i+1:i+2] if e.get("step")=="motion.execute" and e.get("phase")=="running"),event["time"])
        if stop < start:
            continue
        def offset(p):
            t = p["time_from_start"]
            return t["sec"] + t["nanosec"]*1e-9
        duration = offset(pts[-1])
        scale = min(1., (stop-start)/duration) if duration > 0 else 0.
        last = -1.
        for j, p in enumerate(pts):
            t = offset(p)
            if 0 < j < len(pts)-1 and t-last < max(.2, duration/180):
                continue
            last = t
            q = dict(plan["start"], **dict(zip(trajectory["joint_names"],p["positions"])))
            view, _, arms = model.sample(q,view)
            frames.append(dict(time=start+t*scale, arms=arms, view=view, joints=q))
    return frames


def timeline(folder, stage):
    result = stage_timeline(folder, stage)
    parts = phase_folders(folder)[1:]
    sources = set()
    for child in parts:
        meta = read(child / "run.json", {})
        activity = read(child / "activity.json", {})
        child_stage = dict(stage, started=meta.get("started", stage["started"]),
                           updated=activity.get("updated", stage.get("updated", stage["started"])),
                           outcome=activity.get("outcome") or "ended", error=activity.get("error"))
        record = stage_timeline(child, child_stage, frame_folder=folder)
        for event in record["events"]:
            event["record_operation"] = child.name
            # A child ending is a phase transition, not the end of the whole game.
            if event.get("outcome"):
                event["phase_outcome"] = event.pop("outcome")
                event["phase"] = "completed"
                event["step"] = "case4.flip" if child.name.endswith("-flip") else "case4.challenge"
                event.pop("result", None)
        result["events"].extend(record["events"])
        result["frames"].extend(record["frames"])
        result["journal"] = result["journal"] or record["journal"]
        if record["frame_source"]:
            sources.add(record["frame_source"])
    if parts:
        result["events"].sort(key=lambda event: (event["time"], bool(event.get("outcome"))))
        result["frames"].sort(key=lambda frame: frame["time"])
        result["frame_source"] = next(iter(sources)) if len(sources) == 1 else "mixed" if sources else None
    return result


def stage_timeline(folder, stage, *, frame_folder=None):
    raw = list(records(folder/"events.jsonl"))
    journal = bool(raw)
    if not journal:
        raw = list(legacy_events(folder))
    else:
        # Recover any step whose terminal event was interrupted before host journaling.
        captured = {e.get("request") for e in raw if e.get("phase") not in (None,"running","solving")}
        missing = [e for e in legacy_events(folder) if e["request"] not in captured]
        if missing:
            for e in missing:
                begin = next((u["time"] for u in raw if u.get("request")==e["request"]),e["time"])
                e["time"] = max(begin,e["time"])
            raw = sorted(raw+missing,key=lambda e:e["time"])
    started = min(stage["started"], raw[0]["time"]) if raw else stage["started"]
    raw.insert(0,dict(time=started, phase="started"))
    if not raw[-1].get("outcome"):
        raw.append(dict(time=max(raw[-1]["time"],stage.get("updated",started)), outcome=stage["outcome"],
                        error=stage.get("error")))
    model = cal = cal_id = view = None
    q = {}
    try:
        calibration = (folder/"solution.json").read_bytes()
        cal = json.loads(calibration)
        cal_id = hashlib.sha256(calibration).hexdigest()
        xml = (folder/"robot.urdf").read_bytes()
        if hashlib.sha256(xml).hexdigest() == cal["robot_model_sha256"]:
            model = Model(xml,cal)
            q = cal["reference_snapshot"]["joints"]
            frame = model.transforms(q)
            view = basis(*(frame(s+"_arm_base_link")[:3,3] for s in ("left","right")))
    except (FileNotFoundError, KeyError, ValueError):
        pass
    samples = frame_folder if frame_folder and (frame_folder / "joints.jsonl").is_file() else folder
    frames = recorded_frames(samples,model)
    frames = [f for f in frames if started <= f["time"] <= raw[-1]["time"]]
    source = "measured" if frames else None
    if not frames and model is not None:
        frames = plan_frames(folder,model,raw)
        source = "planned" if frames else None
    if frames:
        view = frames[0]["view"]
    state = {}
    events = []
    cursor = 0
    for item in raw:
        stamp = max(events[-1]["time"] if events else started,item["time"])
        e = {k:item[k] for k in ("step","request","phase","details","error","outcome","result","object","dice_result","completion",
                               "roll_number","dice_value","cumulative_total","decision","decision_reason","read_attempt",
                               "current_action","next_action") if k in item}
        e["task"] = stage["task"]
        e["time"] = stamp
        while cursor < len(frames) and frames[cursor]["time"] <= stamp:
            view, q = frames[cursor]["view"], frames[cursor]["joints"]
            cursor += 1
        if item.get("phase")=="running" and item.get("step","").startswith("motion.plan_"):
            state.clear()
        if item.get("pose"):
            pose = item["pose"]
            state.setdefault("poses",[]).append(pose)
            e["candidate"] = {k:pose.get(k) for k in ("attempt","angle_deg","role")}
        if "geometry" in item or "target" in item or "pose" in item:
            state.update({k:item[k] for k in ("geometry","target") if k in item})
            e["targets"] = targets(state,model,q,view) if view is not None else []
        if item.get("observation") and cal:
            obs = observation(item["observation"], cal_id, np.asarray(cal["T_base_head"]))
            if obs:
                key, obj = obs
                e["object"] = "dice_cup" if key=="cup" else "white_die"
                if view is not None:
                    e["observations"] = {key:object_in_view(obj,view)}
        geo = item.get("geometry",{})
        if geo.get("die_base_m") is not None and view is not None:
            e.setdefault("observations",{})["die"] = dict(point=point(view,geo["die_base_m"]), stamp=stamp, source="罩骰规划引用")
        events.append(e)
    for f in frames:
        del f["view"], f["joints"]
    return dict(stage=stage, events=events, frames=frames, frame_source=source, journal=journal)

