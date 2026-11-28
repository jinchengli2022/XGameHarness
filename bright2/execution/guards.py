"""Central execution preconditions; observation never grants motion authority."""
from bright2.contracts import CapabilityError

def check_dispatch(engine, name, cap):
    if engine.closed:
        raise CapabilityError("SESSION_CLOSED", "Start a new session; old plans are invalid")
    if engine.fault and name not in ("robot.state", "session.close", "_perception.abort", "task.case1.status"):
        raise CapabilityError("SESSION_FAULT", "Session is faulted; inspect status, stop/close and re-observe", data=engine.fault)
    if getattr(engine.backend, "observation_pending", False) and name not in (
            "_perception.finish", "_perception.abort", "robot.state", "session.close"):
        raise CapabilityError("OBSERVATION_PENDING", "Finish or abort the current observation first")
    if cap and cap["effect"] == "motion" and not engine.allow_motion:
        raise CapabilityError("READ_ONLY_SESSION", "Session was started without --allow-motion")
    task = getattr(engine.backend, 'case1', None)
    if task and task['state'] != 'complete':
        if name.startswith('motion.plan_') or name in ('motion.execute', 'gripper.command'):
            raise CapabilityError('TASK_OWNS_MOTION', 'Use the Case 1 plan/execute/checkpoint chain; stop before recovery')
