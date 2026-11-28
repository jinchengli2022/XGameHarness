"""Discovery uses domain contracts, without loading robot dependencies."""
from bright2.contracts import CapabilityError
from bright2.contracts import validate
from . import robot, observation, perception, frames, motion, gripper, session, table, cup, dice, game, task

CATALOG = {c["name"]: c for module in (robot, observation, perception, frames, motion, gripper, session, table, cup, dice, game, task) for c in module.CAPABILITIES}

def describe(name):
    if name not in CATALOG:
        raise CapabilityError("UNKNOWN_CAPABILITY", "Unknown capability; use list")
    return CATALOG[name]

def validate_call(name, arguments, execute=False):
    capability = describe(name)
    validate(arguments, capability["input_schema"])
    if capability["implementation"] == "not_implemented":
        raise CapabilityError("NOT_IMPLEMENTED", capability["limitations"][0], status="not_implemented",
                              data={"capability": capability})
    if capability["implementation"] == "legacy_entrypoint":
        raise CapabilityError("LEGACY_ENTRYPOINT", "Use documented native entrypoint outside an agent session",
                              data={"capability": capability})
    if capability["effect"] == "motion" and not execute:
        raise CapabilityError("EXECUTE_REQUIRED", "This operation requires --execute and an allow-motion session")
    if execute and capability["effect"] != "motion":
        raise CapabilityError("UNEXPECTED_EXECUTE", "This capability does not accept --execute")
    return capability
