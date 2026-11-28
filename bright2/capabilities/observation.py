"""observation capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'observation.capture',
  'description': '保存新头部 JPEG、内参与同步双臂状态',
  'implementation': 'available',
  'effect': 'read',
  'handler': 'session',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': True,
  'requires_execute': False,
  'source': 'bright2.adapters.ex001.robot.Robot.snapshot',
  'success_checks': ['new image after request', 'image/state skew <=80 ms', 'matching CameraInfo'],
  'limitations': ['head camera only; no object interpretation'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

def fresh_snapshot(self):
    import math
    import time
    import uuid
    from bright2.adapters.ex001.observation import stamp
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    previous = stamp(self.robot.messages["image"][-1][1]) if self.robot.messages["image"] else -math.inf
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        snap = self.robot.snapshot()
        if snap["stamp"] <= previous:
            continue
        _, info = min(self.robot.messages["info"], key=lambda entry: abs(stamp(entry[1]) - snap["stamp"]))
        if abs(stamp(info) - snap["stamp"]) > 1e-5:
            continue
        snap["info"] = info
        return snap
    raise CapabilityError("NO_FRESH_IMAGE", "No new synchronized image/CameraInfo")

def capture(self):
    import math
    import time
    import uuid
    from bright2.adapters.ex001.observation import stamp
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    snap = self.fresh_snapshot()
    observation_id = "o-" + uuid.uuid4().hex
    directory = self.work / "observations" / observation_id
    directory.mkdir(parents=True)
    raw = bytes(snap["image"].data)
    if not raw.startswith(b"\xff\xd8"):
        raise CapabilityError("IMAGE_FORMAT_CHANGED", "Expected head-camera JPEG")
    (directory / "head.jpg").write_bytes(raw)
    info = snap["info"]
    data = {"observation_id": observation_id, "timestamp_s": snap["stamp"],
            "frame_id": info.header.frame_id, "calibration_id": self.calibration_id,
            "camera": {"K": list(info.k), "D": list(info.d), "width": info.width, "height": info.height,
                       "distortion_model": info.distortion_model}, "joints": snap["joints"],
            "neutral_feedback": {s: p.tolist() for s, p in snap["poses"].items()},
            "image_artifact": str(directory.relative_to(self.work) / "head.jpg"), "motion_authorized": False}
    atomic_json(directory / "observation.json", data)
    if not hasattr(self, 'captured_images'): self.captured_images = {}
    self.captured_images[observation_id] = {'captured_at': time.monotonic(), 'data': data}
    # Bound the in-memory evidence cache; artifacts remain on disk.
    if len(self.captured_images) > 32:
        del self.captured_images[next(iter(self.captured_images))]
    return data
