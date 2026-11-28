"""Session policy independent of ROS: one-use plans, effect gates and faults."""
import time
import uuid

from .catalog import validate_call
from .contracts import CapabilityError, failure, result

PLAN_TTL_S = 60.


class Engine:
    def __init__(self, backend, *, allow_motion=False, clock=time.monotonic):
        self.backend, self.allow_motion, self.clock = backend, allow_motion, clock
        self.revision = 0
        self.plans = {}
        self.fault = None
        self.closed = False

    def stop(self):
        self.plans.clear()
        self.revision += 1
        try:
            return self.backend.stop()
        except Exception as exc:
            self.fault = {"code": "STOP_UNCONFIRMED", "message": str(exc)}
            return {"idle_confirmed": False, "error": self.fault, "load_hold_confirmed": False}

    def tick(self):
        if not self.closed:
            self.backend.tick(monitor=self.fault is None)

    def trip(self, exc):
        self.fault = {"code": "SESSION_FAULT", "message": str(exc)}
        return self.stop()

    def dispatch(self, request):
        name, args = request["capability"], request["input"]
        executed = False
        try:
            internal = name in ("_perception.begin", "_perception.finish", "_perception.abort")
            cap = None if internal else validate_call(name, args, request["execute"])
            if internal and request["execute"]:
                raise CapabilityError("UNEXPECTED_EXECUTE", "Observation protocol never accepts execute")
            if self.closed:
                raise CapabilityError("SESSION_CLOSED", "Start a new session; old plans are invalid")
            if self.fault and name not in ("robot.state", "session.close", "_perception.abort"):
                raise CapabilityError("SESSION_FAULT", "Session is faulted; inspect status, stop/close and re-observe", data=self.fault)
            if getattr(self.backend, "observation_pending", False) and name not in (
                    "_perception.finish", "_perception.abort", "robot.state", "session.close"):
                raise CapabilityError("OBSERVATION_PENDING", "Finish or abort the current observation first")
            if cap and cap["effect"] == "motion" and not self.allow_motion:
                raise CapabilityError("READ_ONLY_SESSION", "Session was started without --allow-motion")
            if name.startswith("motion.plan_"):
                # A new planning attempt invalidates the previous plan, even if it fails.
                self.plans.clear()
                plan = self.backend.plan(name, args)
                token = "p-" + uuid.uuid4().hex
                plan.update(revision=self.revision, expires=self.clock() + PLAN_TTL_S)
                self.plans[token] = plan
                return result(request, "planned", data={"plan_id": token, "valid_for_s": PLAN_TTL_S,
                    "state_revision": self.revision, "summary": plan["summary"],
                    "artifact": plan.get("artifact")}, checks={"planning": "passed", "task": "unknown"})
            if name == "motion.execute":
                plan = self.plans.pop(args["plan_id"], None)
                if plan is None or plan["revision"] != self.revision or self.clock() > plan["expires"]:
                    raise CapabilityError("PLAN_INVALID", "Unknown, consumed, superseded or expired plan; replan")
                self.backend.check_plan(plan)
                self.plans.clear()
                self.revision += 1
                executed = True  # Effects may begin, including hardware enable, before a trajectory is accepted.
                data = self.backend.execute(plan)
                return result(request, data.pop("result_status", "succeeded"), data=data, executed=True,
                              checks={"motion": "passed", "task": "unknown"})
            if name == "gripper.command":
                self.backend.check_gripper_command(args)
                self.plans.clear()
                self.revision += 1
                executed = True
                data = self.backend.gripper_command(args)
                return result(request, data.pop("result_status", "succeeded"), data=data, executed=True,
                              checks={"gripper_command": "completed", "grasp": "unknown"})
            if name == "session.close":
                data = self.backend.close(object_supported=args.get("object_supported", False))
                self.closed = True
                self.plans.clear()
                return result(request, data=data, executed=data.get("control_changed", False))
            if name == "_perception.begin":
                self.plans.clear()
            data = self.backend.read(name, args)
            status = data.pop("result_status", "observed")
            return result(request, status, data=data, checks={"task": "unknown"})
        except CapabilityError as exc:
            if executed:
                recovery = self.trip(exc)
                exc.data.update(stop=recovery)
            return failure(request, exc, executed=executed)
        except Exception as exc:
            if name == "session.close":
                # Close can idle/deactivate a controller before losing feedback.
                # Its support precondition raises CapabilityError above, before effects.
                recovery = self.trip(exc)
                return failure(request, CapabilityError("CLOSE_UNCONFIRMED", str(exc), status="unknown",
                    data={"stop": recovery, "closed": False}), executed=None)
            # Planning/geometry ValueErrors are recoverable; state/transport errors
            # in a live session are not silently ignored while a load may be held.
            recovery = None
            if executed or not isinstance(exc, ValueError):
                recovery = self.trip(exc)
            err = CapabilityError("EXECUTION_FAILED" if executed else "CHECK_FAILED", str(exc),
                                  status="failed" if executed else "rejected",
                                  data={} if recovery is None else {"stop": recovery})
            return failure(request, err, executed=executed)
