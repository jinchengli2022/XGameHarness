"""Local workspace display and operator entry points for the state scripts."""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hashlib
import json
import math
import os
import re
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import parse_qs, urlsplit

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT/"src"))
from bright2.adapters.posebridge.client import request_pose
from bright2.adapters.posebridge.settings import DEFAULT_PATH, DEFAULT_POSEBRIDGE, load_posebridge_settings
from bright2.adapters.posebridge.validation import validate_result
from bright2.contracts import ID_PATTERN, atomic_json
sys.path.insert(0,str(ROOT))
from tools.dashboard.geometry import Model, point
from tools.dashboard import replay
from tools.dashboard.launcher import STAGES, CASE_NAMES, StageBusy, StageLauncher
from tools.dashboard.replay import read

STORE = ROOT/".build/dashboard"
RUNS = ROOT/".build/stages"
CALIB = ROOT/"calibration/urdf-fixed.json"
TASKS = {task: spec[2] for task, spec in STAGES.items()}
TASKS.update(CASE_NAMES)
KINDS = {"cup":"骰盅", "die":"白色大骰子"}


def owner_alive(run):
    try:
        # The kernel start tick distinguishes a matching process from a recycled PID.
        stat = Path(f"/proc/{int(run['pid'])}/stat").read_text().rsplit(")",1)[1].split()
        return stat[0] != "Z" and stat[19] == run["process_start"]
    except (OSError, ValueError, KeyError, IndexError):
        return False


def run_info(folder):
    if folder.is_symlink() or not folder.is_dir():
        return None
    meta = read(folder/"run.json", {})
    prefix = folder.name.split("-")[0]
    case_task = f"case{meta['case']}" if "case" in meta else None
    task = meta.get("task") or case_task or {
        "grasp":"grasp_cup", "reset":"release_and_home", "reveal":"reveal_and_read_dice",
        "cover":"cover_dice", "shake":"shake_cup", "replace":"replace_cup",
        **{name: name for name in CASE_NAMES},
    }.get(prefix)
    if task not in TASKS:
        return None
    info = read(folder/"activity.json", {})
    active = owner_alive(meta)
    parts = replay.phase_folders(folder)[1:]
    arm = meta.get("arm")
    if parts:
        child = parts[-1]
        child_info = read(child / "activity.json", {})
        child_meta = read(child / "run.json", {})
        if info.get("outcome"):
            info = dict(child_info, **info)
        elif child_info.get("outcome"):
            # Keep the parent's transition visible until the next phase begins.
            info = dict(child_info, **info)
            info.pop("outcome", None)
            info.pop("result", None)
        else:
            info = dict(info, **child_info)
        arm = (info.get("result") or {}).get("arm") or child_meta.get("arm", arm)
        info["phase_operations"] = [part.name for part in parts]
    if not meta and not info and not (folder/"requests").is_dir():
        return None
    start = meta.get("started") or folder.stat().st_mtime
    if not info and not active:
        requests = sorted((folder/"requests").glob("*.json"), key=lambda p:p.stat().st_mtime)
        if requests:
            last = read(requests[-1],{})
            info = dict(step=last.get("capability"),error=last.get("error"),phase=last.get("status"))
            if last.get("status") in ("failed","rejected","unknown"):
                info["outcome"] = last["status"]
    return dict(info, active=bool(active), name=TASKS[task], task=task, arm=arm,
                operation=folder.name, started=start, outcome=info.get("outcome") or (None if active else "ended"))


def runs():
    stages = [stage for folder in RUNS.iterdir() if (stage := run_info(folder))] if RUNS.is_dir() else []
    children = {operation for stage in stages for operation in stage.get("phase_operations", [])}
    return [stage for stage in stages if stage["operation"] not in children]


def summary(stage):
    info = {k:stage[k] for k in ("operation","started","updated","name","task","arm","outcome","error","phase_operations") if k in stage}
    console = STORE / "launches" / stage["operation"] / "console.log"
    if console.is_file():
        info["console_log"] = str(console)
    return info


def stage_snapshot():
    latest = max(runs(), key=lambda r:(r["active"],r["started"]), default=None)
    if not latest or not latest["active"]:
        for path in STORE.glob("prompt-*.json"):
            prompt = read(path,{})
            if owner_alive(prompt) and prompt.get("task") in TASKS:
                return dict(prompt,active=True,name=TASKS[prompt["task"]],step="等待选臂")
        attempted = read(STORE/"placeholder.json",{})
        if attempted.get("task") in TASKS and (not latest or attempted["started"]>latest["started"]):
            return dict(attempted,active=False,name=TASKS[attempted["task"]],outcome="placeholder")
    return latest


def validate_zone(data):
    keys = ("x","y","z","length","width")
    if not isinstance(data,dict) or set(data)!=set(keys):
        raise ValueError("请输入中心点、长和宽")
    if not all(type(data[k]) in (int,float) and math.isfinite(data[k]) for k in keys):
        raise ValueError("请输入有限数值，单位为毫米")
    if not (data["length"]>0 and data["width"]>0):
        raise ValueError("长和宽必须大于零")
    return {k:data[k] for k in keys}


class Workspace:
    def __init__(self):
        raw = CALIB.read_bytes()
        self.cal = json.loads(raw)
        self.cal_id = hashlib.sha256(raw).hexdigest()
        self.lock = threading.RLock()
        self.history = deque(maxlen=1800)
        self.model = self.view = self.arms = self.q = None
        self.received = self.stamp = self.mode = self.ready = None
        self.sensor = "等待 ROS"
        self.objects = read(STORE/"objects.json", {})
        self.stage = None
        self.launcher = StageLauncher(ROOT)
        self.zone = read(STORE/"zone.json")
        self.reading = 0
        self.notes = {}
        self.stop = threading.Event()
        self.child = None
        self.last_sample = 0.

    def observe(self, key, pos, axis, stamp, camera, source):
        if pos is None:
            return
        obj = dict(base=point(camera,np.array(pos)), stamp=stamp, source=source)
        if axis is not None:
            obj["axis"] = (camera[:3,:3] @ np.asarray(axis)).tolist()
        self.save_object(key,obj)

    def save_object(self, key, obj):
        with self.lock:
            prior = self.objects.get(key,{})
            if obj["stamp"] < prior.get("stamp",0) or (obj["stamp"] == prior.get("stamp") and obj.keys() <= prior.keys()):
                return
            self.objects[key] = obj
            atomic_json(STORE/"objects.json",self.objects)

    def archived(self,data):
        if data:
            obs = replay.observation(data,self.cal_id,np.asarray(self.cal["T_base_head"]))
            if obs:
                self.save_object(*obs)

    def stages(self):
        for p in RUNS.glob("*/requests/*.json"):
            r = read(p,{})
            if r.get("capability")=="perception.locate_object" and r.get("status")=="observed":
                self.archived(r.get("data"))
        while not self.stop.is_set():
            try:
                stage = stage_snapshot()
                if stage:
                    for obs in stage.get("observations",{}).values():
                        self.archived(obs)
                    self.archived(stage.get("observation"))
                with self.lock:
                    self.stage = stage
            except (OSError,ValueError,KeyError) as exc:
                print("stage reader:",exc,file=sys.stderr,flush=True)
            self.stop.wait(.25)

    def feed(self):
        code = (HERE/"ros_feed.py").read_text()
        cmd = ["docker","exec","-i","ex001_client-robot_client-1","bash","-c",
               'source /opt/xr/setup.bash >&2 && exec python3 -u -c "$1"',"observer",code]
        while not self.stop.is_set():
            try:
                with subprocess.Popen(cmd, stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as proc:
                    self.child = proc
                    try:
                        for line in proc.stdout:
                            d = json.loads(line)
                            if "urdf" in d:
                                if hashlib.sha256(d["urdf"].encode()).hexdigest()!=self.cal["robot_model_sha256"]:
                                    raise ValueError("URDF 与工作区标定不匹配")
                                with self.lock:
                                    self.model = Model(d["urdf"],self.cal)
                                    self.history.clear()
                                continue
                            view, cam, arms = self.model.sample(d["joints"])
                            with self.lock:
                                self.view,self.arms,self.q = view,arms,d["joints"]
                                self.stamp,self.received = d["stamp"],time.time()
                                self.mode,self.ready = d.get("mode"),d.get("ready")
                                self.history.append((self.stamp,cam))
                                self.sensor = "在线"
                                stage = self.stage
                            if (stage and stage.get("active") and stage.get("operation") and
                                    self.received-self.last_sample >= .25 and abs(self.stamp-self.received)<2):
                                self.last_sample = self.received
                                path = RUNS/stage["operation"]/"joints.jsonl"
                                if (path.parent/"run.json").is_file():
                                    try:
                                        with path.open("a") as stream:
                                            stream.write(json.dumps(dict(time=self.received, stamp=self.stamp, joints=d["joints"],
                                                                         mode=self.mode,ready=self.ready),allow_nan=False)+"\n")
                                    except OSError:
                                        pass
                    finally:
                        proc.stdin.close()
                        self.child = None
                if not self.stop.is_set():
                    raise OSError("ROS 订阅已断开")
            except (ValueError,OSError,KeyError,RuntimeError) as exc:
                with self.lock:
                    self.sensor = str(exc)
            self.stop.wait(2)

    def snapshot(self):
        with self.lock:
            now = time.time()
            stage = self.stage
            target = stage.get("target") if stage else None
            objects, targets = {}, []
            if self.view is not None:
                objects = {name:replay.object_in_view(obj,self.view) for name,obj in self.objects.items()}
                if stage:
                    if stage["active"] and (stage.get("task") in CASE_NAMES or
                                            stage.get("task") in ("grasp_cup", "reveal_and_read_dice", "replace_cup")):
                        current = stage.get("observations")
                        if current is not None:
                            objects = {}
                            for data in current.values():
                                obs = replay.observation(data,self.cal_id,np.asarray(self.cal["T_base_head"]))
                                if obs:
                                    objects[obs[0]] = replay.object_in_view(obs[1],self.view)
                        else:
                            objects = {name:obj for name,obj in objects.items() if obj["stamp"] >= stage.get("started",0)-.1}
                    targets = replay.targets(stage,self.model,self.q,self.view)
            zone = self.zone
            if zone and "base_center_m" in zone and self.view is not None:
                center = np.round(np.asarray(point(self.view,zone["base_center_m"]))*1000,3)
                zone = dict(zip(("x","y","z"),center),length=zone["length"],width=zone["width"])
            elif zone and "base_center_m" in zone:
                zone = None
            return dict(now=now, stamp=self.stamp, connected=self.sensor=="在线" and self.received is not None
                        and now-self.received<2 and abs(now-self.stamp)<2,
                        sensor=self.sensor, mode=self.mode, ready=self.ready, arms=self.arms or {},
                        objects=objects, targets=targets, target_status=target.get("status") if target else None,
                        stage={k:v for k,v in stage.items() if k not in ("observation","observations","target","geometry","poses")} if stage else None,
                        zone=zone, locating=bool(self.reading), web_run=self.launcher.status(), notes=dict(self.notes))

    def locate(self):
        with self.lock:
            if self.view is None or self.received is None or time.time()-self.received>2:
                raise ValueError("等待实时关节反馈后再定位")
            self.reading += 1
            self.notes={}
        threading.Thread(target=self.locate_pair,daemon=True).start()
        return True

    def locate_pair(self):
        try:
            settings = load_posebridge_settings(DEFAULT_PATH) if DEFAULT_PATH.is_file() else dict(DEFAULT_POSEBRIDGE)
            for key, selector in (("cup","dice_cup"),("die","white_die")):
                try:
                    with tempfile.TemporaryDirectory(dir=STORE) as tmp:
                        r = request_pose(settings,Path(tmp),obj=selector)
                    if validate_result(r,settings,expected_object=KINDS[key]) is None:
                        raise ValueError("本帧未检出")
                    if r.get("pose_validation",{}).get("status")!="accepted" or r.get("frame_id")!=settings["frame_id"]:
                        raise ValueError("深度或相机坐标系未通过校验")
                    stamp = r["timestamp_ms"]/1000
                    with self.lock:
                        closest,cam = min(self.history,key=lambda t:abs(t[0]-stamp))
                    if abs(closest-stamp)>.10:
                        raise ValueError("缺少采集时的同步关节反馈")
                    pos = (r.get("cup_center_camera_m") or r.get("center_camera_m")) if key=="cup" else r.get("center_camera_m")
                    if pos is None:
                        raise ValueError("缺少有效三维中心点")
                    self.observe(key,pos,r.get("cup_opening_direction_camera"),stamp,cam,"手动定位")
                except (ValueError,RuntimeError,OSError,KeyError) as exc:
                    with self.lock:
                        self.notes[key]=str(exc)
        finally:
            with self.lock:
                self.reading -= 1


class Handler(BaseHTTPRequestHandler):
    def send(self,status,data,mime="application/json; charset=utf-8"):
        raw = data if isinstance(data,bytes) else json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type",mime)
        self.send_header("Content-Length",str(len(raw)))
        self.send_header("Cache-Control","no-store" if mime.startswith("application/json") else "no-cache")
        self.send_header("X-Content-Type-Options","nosniff")
        if mime.startswith("text/html"):
            self.send_header("Content-Security-Policy", "frame-ancestors 'self' vscode-webview:")
        self.end_headers()
        self.wfile.write(raw)

    def stage_log(self, operation, query):
        try:
            offset = int(parse_qs(query).get("offset", ["0"])[0])
            if offset < 0:
                raise ValueError
        except ValueError:
            return self.send(400, {"error": "日志位置无效"})
        run = RUNS / operation
        web = self.server.workspace.launcher.logs / operation
        exit_code = read(web / "launch.json", {}).get("returncode")
        for path, source in ((web / "console.log", "console"), (run / "events.jsonl", "events"),
                             (run / "activity.json", "activity")):
            if path.parent.is_symlink() or path.is_symlink() or not path.is_file():
                continue
            with path.open("rb") as stream:
                size = os.fstat(stream.fileno()).st_size
                # activity.json is an atomically replaced snapshot; always send it whole.
                start = 0 if source == "activity" or offset > size else offset
                stream.seek(start)
                raw = stream.read() if source == "activity" else stream.read(128 * 1024)
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Log-Source", source)
            if source == "console" and isinstance(exit_code, int):
                self.send_header("X-Log-Exit", str(exit_code))
            self.send_header("X-Log-Start", str(start))
            self.send_header("X-Log-More", "1" if start + len(raw) < size else "0")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        return self.send(404, {"error": "该阶段暂无日志"})

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/api/state":
            return self.send(200,self.server.workspace.snapshot())
        if path == "/api/history":
            return self.send(200,sorted((summary(s) for s in runs() if not s["active"]),
                                        key=lambda s:s["started"],reverse=True))
        image_match = re.fullmatch(rf"/api/stage-image/({ID_PATTERN})/({ID_PATTERN})", path)
        if image_match:
            for run in replay.phase_folders(RUNS / image_match[1]):
                folder = run / "observations" / image_match[2]
                annotated = folder / "annotated"
                image = annotated if annotated.is_file() else folder / "head.jpg"
                if image.is_file():
                    mime = read(folder / "annotated.json", {}).get("media_type", "image/jpeg") if image == annotated else "image/jpeg"
                    return self.send(200, image.read_bytes(), mime)
            return self.send(404, {"error": "该次读点图像尚未保存"})
        log_match = re.fullmatch(rf"/api/stage-log/({ID_PATTERN})", path)
        if log_match:
            return self.stage_log(log_match[1], urlsplit(self.path).query)
        match = re.fullmatch(rf"/api/history/({ID_PATTERN})",path)
        if match:
            folder = RUNS/match[1]
            stage = run_info(folder)
            if stage and not stage["active"]:
                return self.send(200,replay.timeline(folder,summary(stage)))
            return self.send(404,{"error":"未找到已结束的阶段"})
        files = {"/":("index.html","text/html; charset=utf-8"),"/app.js":("app.js","text/javascript"),
                 "/scene.js":("scene.js","text/javascript"),"/player.js":("player.js","text/javascript"),"/controls.js":("controls.js","text/javascript"),"/style.css":("style.css","text/css"),
                 "/vendor/three.module.min.js":("vendor/three.module.min.js","text/javascript"),
                 "/vendor/OrbitControls.js":("vendor/OrbitControls.js","text/javascript")}
        if path not in files:
            return self.send(404,{"error":"not found"})
        name,mime = files[path]
        self.send(200,(HERE/"static"/name).read_bytes(),mime)

    def do_POST(self):
        w = self.server.workspace
        origin=self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            return self.send(403,{"error":"跨站请求"})
        if self.headers.get_content_type()!="application/json":
            return self.send(415,{"error":"需要 JSON"})
        try:
            size=int(self.headers.get("Content-Length","0"))
            if not 0<size<=2048:
                raise ValueError("请求大小无效")
            data=json.loads(self.rfile.read(size))
            if self.path in ("/api/stage-start", "/api/case-start", "/api/stage-interrupt"):
                caller = urlsplit(origin or "")
                if (caller.scheme not in ("http", "https") or caller.hostname not in ("localhost", "127.0.0.1", "::1")
                        or caller.netloc != self.headers.get("Host")):
                    return self.send(403, {"error": "请从本机端口转发的观测台操作"})
                if self.path == "/api/stage-interrupt":
                    if not isinstance(data, dict) or set(data) != {"operation"}:
                        raise ValueError("缺少当前运行编号")
                    return self.send(202, w.launcher.interrupt(data["operation"]))
                with w.lock:
                    start = w.launcher.start_case if self.path == "/api/case-start" else w.launcher.start
                    launched = start(data)
                return self.send(202, launched)
            if self.path=="/api/zone":
                zone=validate_zone(data)
                with w.lock:
                    if w.view is None or time.time()-w.received>2:
                        raise ValueError("等待实时基座位置后再保存区域")
                    center = np.array([zone[k] for k in ("x","y","z")])/1000
                    saved = dict(base_center_m=point(np.linalg.inv(w.view),center),length=zone["length"],width=zone["width"])
                    atomic_json(STORE/"zone.json",saved)
                    w.zone=saved
                return self.send(200,{"zone":zone})
            if self.path=="/api/locate":
                return self.send(202,{"started":w.locate()})
            self.send(404,{"error":"not found"})
        except StageBusy as exc:
            self.send(409, {"error": str(exc)})
        except (ValueError,OSError,OverflowError) as exc:
            self.send(400,{"error":str(exc)})

    def log_message(self,*args):
        pass


def main():
    STORE.mkdir(parents=True,exist_ok=True)
    w=Workspace()
    server=ThreadingHTTPServer(("127.0.0.1",int(os.environ.get("HARNESS_VIEW_PORT","8894"))),Handler)
    server.workspace=w
    def stop(*_):
        w.stop.set()
        threading.Thread(target=server.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    for work in (w.feed,w.stages):
        threading.Thread(target=work,daemon=True).start()
    try:
        server.serve_forever()
    finally:
        if w.child and w.child.stdin:
            w.child.stdin.close()
        server.server_close()


if __name__=="__main__":
    main()
