"""Session policy independent of ROS: one-use plans, effect gates and faults."""
import time
from bright2.execution.guards import check_dispatch
from bright2.execution.plans import PlanStore
from bright2.execution.plans import PLAN_TTL_S

from bright2.capabilities.registry import validate_call
from bright2.contracts import CapabilityError
from bright2.contracts import failure
from bright2.contracts import result



class Engine:
    def __init__(self, backend, *, allow_motion=False, clock=time.monotonic):
        self.backend, self.allow_motion, self.clock = backend, allow_motion, clock
        self.revision = 0
        self.plans = PlanStore(clock)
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
            check_dispatch(self, name, cap)
            if name.startswith("motion.plan_"):
                # A new planning attempt invalidates the previous plan, even if it fails.
                self.plans.clear()
                plan = self.backend.plan(name, args)
                token = self.plans.issue(plan, self.revision)
                return result(request, "planned", data={"plan_id": token, "valid_for_s": PLAN_TTL_S,
                    "state_revision": self.revision, "summary": plan["summary"],
                    "artifact": plan.get("artifact")}, checks={"planning": "passed", "task": "unknown"})
            if name == "motion.move_target":
                self.plans.clear()
                prepared = self.backend.prepare_direct(args)
                self.revision += 1
                executed = True
                data = self.backend.move_target(prepared)
                return result(request, "succeeded", data=data, executed=True,
                              checks={"motion": "passed", "task": "unknown"})
            if name == "motion.execute":
                plan = self.plans.consume(args["plan_id"], self.revision)
                self.backend.check_plan(plan)
                self.plans.clear()
                self.revision += 1
                executed = True  # Effects may begin, including hardware enable, before a trajectory is accepted.
                data = self.backend.execute(plan)
                checks = {"motion": "passed", "task": "unknown"}
                return result(request, data.pop("result_status", "succeeded"), data=data, executed=True,
                              checks=checks)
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
            if name == "_perception.begin" or (cap and cap['effect'] == 'state'):
                self.plans.clear()
            data = self.backend.read(name, args)
            status = data.pop("result_status", "observed")
            checks = {"task": "unknown"}
            return result(request, status, data=data, checks=checks)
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
