import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen
import numpy as np

from tools.dashboard import geometry
from tools.dashboard import server, replay
from bright2.agent.foreground import record_progress


class DashboardTests(unittest.TestCase):
    def test_midpoint_axes_and_rotation(self):
        left=np.array([.2,.266,.75])
        right=np.array([.2,-.266,.75])
        t=geometry.basis(left,right)
        np.testing.assert_allclose(geometry.point(t,(left+right)/2),[0,0,0])
        np.testing.assert_allclose(geometry.point(t,left),[0,.266,0])
        self.assertAlmostEqual(np.linalg.det(t[:3,:3]),1)
        self.assertGreater(t[0,0],0)
        tilted=geometry.basis(left+np.array([.01,0,.02]),right)
        np.testing.assert_allclose(tilted[2,:3],[0,0,1])
        self.assertAlmostEqual(np.dot(tilted[0,:3],left+[.01,0,.02]-right),0)

    def test_saved_area_is_fixed_on_table_when_lift_changes(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(server,"STORE",Path(tmp)):
            cal=Path(tmp)/"cal.json"
            cal.write_text("{}")
            with patch.object(server,"CALIB",cal):
                w=server.Workspace()
                w.view=np.eye(4)
                w.view[2,3]=-.75
                w.received=time.time()
                srv=server.ThreadingHTTPServer(("127.0.0.1",0),server.Handler)
                srv.workspace=w
                thread=threading.Thread(target=srv.serve_forever,daemon=True)
                thread.start()
                try:
                    data=dict(x=350,y=-25,z=-50,length=140,width=100)
                    url='http://127.0.0.1:'+str(srv.server_port)+'/api/zone'
                    req=Request(url,data=json.dumps(data).encode(),headers={'Content-Type':'application/json'})
                    with urlopen(req,timeout=3) as r:
                        self.assertEqual(json.load(r)['zone'],data)
                    restored=server.Workspace()
                    restored.view=np.eye(4)
                    restored.view[2,3]=-.85
                    self.assertAlmostEqual(restored.snapshot()['zone']['z'],-150)
                finally:
                    srv.shutdown()
                    srv.server_close()
                    thread.join()

    def test_owner_exit_and_stale_feedback(self):
        self.assertFalse(server.owner_alive({"pid":0,"process_start":"0"}))
        with self.assertRaises(ValueError):
            server.validate_zone(dict(x=1,y=0,z=0,length=0,width=10))

    def test_prompt_is_current_only_while_owner_is_alive(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(server,"STORE",Path(tmp)), patch.object(server,"RUNS",Path(tmp)/"runs"):
            marker=Path(tmp)/"prompt-test.json"
            prompt=dict(task="grasp_cup",pid=os.getpid(),operation="grasp-test",
                        process_start=Path("/proc/self/stat").read_text().rsplit(")",1)[1].split()[19])
            marker.write_text(json.dumps(prompt))
            self.assertEqual(server.stage_snapshot()["step"],"等待选臂")
            prompt["process_start"]="expired"
            marker.write_text(json.dumps(prompt))
            self.assertIsNone(server.stage_snapshot())

    def test_stage_journal_replays_both_observations_then_solver_attempts_and_rejection(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            xml = b'<robot name="test"/>'
            matrix = np.eye(4).tolist()
            (folder/"robot.urdf").write_bytes(xml)
            calibration = json.dumps(dict(robot_model_sha256=hashlib.sha256(xml).hexdigest(),
                                          T_base_head=matrix,reference_snapshot={"joints":{}})).encode()
            (folder/"solution.json").write_bytes(calibration)
            cal_id = hashlib.sha256(calibration).hexdigest()
            progress = {}
            def record(**event):
                record_progress(folder,progress,event)
            for name, co in (("white_die",[.1,0,0]),("dice_cup",[.2,0,0])):
                obs = dict(object=name,calibration_id=cal_id,depth_verified=True,timestamp_ms=1000,center_camera_m=co)
                if name=="dice_cup":
                    obs.update(cup_center_camera_m=co,cup_opening_direction_camera=[0,0,-1],matrix_camera=matrix)
                record(step="perception.locate_object",phase="observed",observation=obs,request=name)
            self.assertEqual(set(progress["observations"]), {"white_die","dice_cup"})
            record(step="motion.plan_cup",phase="running",target=None,request="plan")
            for i, role in enumerate(("rejected","feasible","selected")):
                record(step="motion.plan_cup",request="plan",phase="solving",
                       pose=dict(arm="right",attempt=i+1,angle_deg=i,entry=matrix,closing=matrix,role=role))
            err = dict(code="CHECK_FAILED",message="轨迹未通过")
            record(step="motion.plan_cup",request="plan",phase="rejected",error=err)
            record(outcome="rejected",error=err)
            with (folder/'events.jsonl').open('a') as interrupted:
                interrupted.write('{"partial"')
            def arm_frame(link):
                base = np.eye(4)
                base[1,3] = .2 if link.startswith('left') else -.2
                return base
            with patch.object(replay, "Model") as model:
                model.return_value.transforms.return_value = arm_frame
                data=replay.timeline(folder,dict(started=1.,outcome="rejected"))
            events=data["events"]
            self.assertEqual(list(events[1]["observations"]), ["die"])
            self.assertEqual(list(events[2]["observations"]), ["cup"])
            self.assertEqual(events[2]["observations"]["cup"]["matrix"],matrix)
            attempts=[e for e in events if "candidate" in e]
            self.assertEqual([e["candidate"]["role"] for e in attempts], ["rejected","feasible","selected"])
            self.assertEqual([t["tip"] for t in attempts[-1]["targets"] if not t["ghost"]],["entry","closing"])
            self.assertEqual(events[-1]["error"],err)
            self.assertEqual(data["frames"],[])

    def test_legacy_archive_missing_run_metadata_and_unrecorded_candidates(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(server,"RUNS",Path(tmp)):
            stage=Path(tmp)/"grasp-archived"
            requests=stage/"requests"
            requests.mkdir(parents=True)
            (requests/"grasp-archived-plan.json").write_text(json.dumps(
                dict(request_id="plan",capability="motion.plan_cup",status="rejected",error={"message":"IK"},data={})))
            index=server.runs()
            self.assertEqual(len(index),1)
            self.assertFalse(index[0]["active"])
            history=replay.timeline(stage,server.summary(index[0]))
            self.assertFalse(history["journal"])
            self.assertEqual(history["events"][-1]["outcome"],"rejected")
            self.assertFalse(any("candidate" in e for e in history["events"]))
