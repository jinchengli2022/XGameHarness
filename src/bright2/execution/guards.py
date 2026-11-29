"""Central execution preconditions; observation never grants motion authority."""
from bright2.contracts import CapabilityError

def check_dispatch(engine, name, cap):
    if engine.closed:
        raise CapabilityError("SESSION_CLOSED", "Start a new session; old plans are invalid")
    if getattr(engine.backend, "observation_pending", False) and name not in (
            "_perception.finish", "_perception.abort", "robot.state", "session.close"):
        raise CapabilityError("OBSERVATION_PENDING", "Finish or abort the current observation first")
    if cap and cap["effect"] == "motion" and not engine.allow_motion:
        raise CapabilityError("READ_ONLY_SESSION", "Session was started without --allow-motion")
