"""Read-only URDF geometry in the arm-base midpoint coordinate system."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from bright2.core.frames import pose_from_xyzrpy


def basis(left, right):
    origin = (left + right) / 2
    y = left - right
    y[2] = 0
    y /= np.linalg.norm(y)
    z = np.array([0., 0., 1.])
    x = np.cross(y, z)
    if x[0] <= 0:
        raise ValueError("arm-base ordering is inconsistent with the front of this robot")
    view = np.eye(4)
    view[:3, :3] = [x, y, z]
    view[:3, 3] = -view[:3, :3] @ origin
    return view


def point(t, p):
    return (t[:3,:3] @ p + t[:3,3]).tolist()


class Model:
    def __init__(self, xml, calibration):
        self.joints = {}
        self.tcp = {side: np.asarray(calibration["pairs"][side]["robot_mapping_candidate"]["T_link6_tcp_assumed"])
                    for side in ("left","right")}
        for j in ET.fromstring(xml).findall("joint"):
            origin = j.find("origin")
            def numbers(key, default):
                return list(map(float,(origin.get(key,default) if origin is not None else default).split()))
            transform = pose_from_xyzrpy(numbers("xyz","0 0 0")+numbers("rpy","0 0 0"))
            axis = j.find("axis")
            axis = np.fromstring(axis.get("xyz"),sep=" ") if axis is not None else None
            mimic = j.find("mimic")
            name, scale, offset = j.get("name"), 1., 0.
            if mimic is not None:
                name = mimic.get("joint")
                scale, offset = float(mimic.get("multiplier",1)), float(mimic.get("offset",0))
            self.joints[j.find("child").get("link")] = (j.find("parent").get("link"), transform,
                                                      j.get("type"), name, axis, scale, offset)

    def transforms(self, q):
        cache = {"base_link": np.eye(4)}
        def frame(link):
            if link not in cache:
                parent, rest, kind, key, axis, scale, offset = self.joints[link]
                t = frame(parent) @ rest
                if kind != "fixed":
                    v = q[key]*scale+offset
                    if not math.isfinite(v):
                        raise ValueError("invalid joint feedback")
                    if kind == "prismatic":
                        t[:3,3] += t[:3,:3] @ (axis*v)
                    else:
                        t[:3,:3] = t[:3,:3] @ Rotation.from_rotvec(axis*v).as_matrix()
                cache[link] = t
            return cache[link]
        return frame

    def sample(self, q, view=None):
        f = self.transforms(q)
        if view is None:
            view = basis(*(f(s+"_arm_base_link")[:3,3] for s in ("left","right")))
        arms = {}
        for s in ("left","right"):
            prefix = s+"_arm_"
            def position(name):
                return point(view, f(prefix+name)[:3,3])
            tcp = view @ f(prefix+"link6") @ self.tcp[s]
            arms[s] = {"chain":[position("base_link")]+[position("link"+str(j)) for j in range(1,7)],
                       "palm":position("gripper_base_link"),
                       "jaws":[[position("gripper_"+jaw+"_link"),position("gripper_"+jaw+"_tip_link")]
                               for jaw in ("left","right")],
                       "tcp":tcp.tolist(), "angle":q[prefix+"gripper"]}
        return view, f("camera_head_front_color_optical_frame"), arms

    def targets(self, target, q, view):
        if not target:
            return []
        frame = target["frame"]
        if frame == "home":
            home = dict(q, **target["body"])
            for side in self.tcp:
                home.update({f"{side}_arm_joint{i}":0. for i in range(1,7)})
            at = self.transforms(home)
            return [{"arm":s,"matrix":(view @ at(s+"_arm_link6") @ self.tcp[s]).tolist()} for s in self.tcp]
        side = target["arm"]
        if frame == "base_link":
            return [{"arm":side,"matrix":(view @ np.asarray(target["matrix"])).tolist()}]
        if frame == side+"_neutral":
            zero = dict(q, **{f"{side}_arm_joint{i}":0. for i in range(1,7)})
            neutral = self.transforms(zero)(side+"_arm_link6")
            return [{"arm":side,"point":point(view @ neutral,target["point"])}]
        return []
