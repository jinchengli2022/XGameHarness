from bright2.core.calibration import validate_urdf_model, validate_fixed_body
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.constants import HOME_BODY
import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import signal
import time
from bright2.adapters.ex001.robot import Robot
from bright2.adapters.ex001.robot import check_mode_status
from bright2.adapters.posebridge.validation import convert_object
from bright2.adapters.posebridge.settings import validate_posebridge
from bright2.adapters.ex001.observation import stamp
from bright2.adapters.ex001.observation import observation_joint_deltas
from bright2.adapters.ex001.observation import checked_compute
from bright2.adapters.ex001.observation import match_capture
from bright2.adapters.ex001.observation import observation_age
from bright2.adapters.ex001.observation import prepare_target

"""Container worker: subscriptions, geometry and optional planning; never motion."""


class ReadOnlyRobot(Robot):
    def __init__(self):
        super().__init__()
        self.initial = None
        # Keep timestamped feedback across the bounded HTTP request. Images stay short.
        for name in ("joints", "left", "right", "info"):
            self.messages[name] = deque(maxlen=40000 if name != "info" else 8192)

    def spin(self, seconds=.02):
        super().spin(seconds)
        if self.initial is not None:
            self.observation_drift = observation_joint_deltas(self.check_body(), self.initial)
            check_mode_status(self.mode, time.monotonic() - self.mode_received, expected_mode=1)

    def check_body(self):
        if getattr(self, "solution", {}).get("status") == "urdf_fixed_camera":
            state = self.state()
            validate_fixed_body(self.solution, state)
            return state
        return super().check_body()

    def switch(self, *args, **kwargs):
        raise RuntimeError("motion is unavailable in the object-pose preview")

    enable_test = switch
    execute = switch


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work", type=Path, required=True)
    args = parser.parse_args(argv)
    work = args.work
    output = work / "result"
    output.mkdir()
    (work / "worker.pid").write_text(str(os.getpid()))
    report = {"schema_version": 1, "status": "preparing", "executed": False,
              "motion_authorized": False,
              "limitations": ["Calibration and object-model accuracy require physical validation.",
                              "Preview is a timestamped observation, not a live or executable target.",
                              "Planning scene may omit real table/cup obstacles."]}
    robot = None
    def save():
        (output / "preview.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        settings = validate_posebridge(json.loads((work / "settings.json").read_text()))
        raw = (work / "solution.json").read_bytes()
        solution = json.loads(raw)
        if solution["status"] not in ("static_camera_pairs_candidate", "urdf_fixed_camera"):
            raise ValueError("unsupported calibration")
        for name, expected in solution["reference_snapshot"]["source_sha256"].items():
            actual = hashlib.sha256((Path("/opt/xr/config/calibration") / name).read_bytes()).hexdigest()
            if actual != expected:
                raise RuntimeError("manufacturer calibration changed: " + name)
        report.update(solution_sha256=hashlib.sha256(raw).hexdigest(), settings=settings)
        robot = ReadOnlyRobot()
        robot.solution = solution
        if solution.get("status") == "urdf_fixed_camera":
            validate_urdf_model(solution, robot.description())
        initial = robot.snapshot()
        end = time.monotonic() + 5
        while robot.mode is None and time.monotonic() < end:
            robot.spin()
        check_mode_status(robot.mode, time.monotonic() - robot.mode_received, expected_mode=1)
        robot.initial = robot.check_body()
        report["initial_joints"] = robot.initial
        print("BRIGHT2_POSE_READY", flush=True)
        deadline = time.monotonic() + settings["timeout_s"] + 45
        while not (work / "input.json").exists():
            robot.spin()
            if time.monotonic() > deadline:
                raise TimeoutError("PoseBridge input timeout")
        result = json.loads((work / "input.json").read_text())
        report["request_id"] = result.get("request_id")
        converted = convert_object(result, settings, solution)
        report.update(converted)
        if result["status"] != "estimated":
            save()
            return 2
        capture = match_capture(robot, result, solution, settings, initial["stamp"])
        report["capture"] = {k: v for k, v in capture.items() if k not in ("poses", "camera_received_monotonic")}
        report["capture"]["neutral_feedback"] = {s: p.tolist() for s, p in capture["poses"].items()}
        report["observation_age_s"] = observation_age(capture)
        save()
        if report["target"]["status"] == "geometry_ready":
            prepare_target(robot, solution, capture, report["target"], output)
        robot.spin()
        report["observation_age_s"] = observation_age(capture)
        report["status"] = "preview_ready" if report["target"]["status"] == "preview_ready" else "observed"
        report["final_joints"] = robot.state()
        save()
        return 2 if report["target"]["status"] == "ik_unavailable" else 0
    except (Exception, KeyboardInterrupt) as exc:
        report["status"] = "interrupted" if isinstance(exc, KeyboardInterrupt) else "failed"
        report["error"] = str(exc)
        # Geometry from a rejected run must never look like a usable target.
        report["target"] = {"status": "invalidated"}
        save()
        return 1
    finally:
        if robot is not None:
            robot.close()


if __name__ == "__main__":
    raise SystemExit(main())
