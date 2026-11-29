"""observation capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'observation.capture',
  'description': '保存新头部 JPEG、内参与最接近图像时刻的双臂状态',
  'implementation': 'available',
  'effect': 'read',
  'handler': 'session',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.adapters.ex001.robot.Robot.snapshot',
  'success_checks': ['new image after request', 'nearest timestamped feedback', 'matching camera frame/model'],
  'limitations': ['head camera only; no object interpretation'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

def fresh_snapshot(self):
    import math
    from bright2.adapters.ex001.observation import check_camera_info, stamp
    previous = stamp(self.robot.messages["image"][-1][1]) if self.robot.messages["image"] else -math.inf
    snap = self.robot.snapshot(after_stamp=previous)
    check_camera_info(snap["info"], self.solution)
    return snap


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
            "image_age_s": snap["image_age_s"], "skew_ms": snap["skew_ms"],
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
