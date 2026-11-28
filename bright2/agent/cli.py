"""Machine-readable CLI. stdout is exactly one JSON result; no implicit motion."""
import argparse
from contextlib import redirect_stdout
import math
from pathlib import Path
import sys
import uuid

from bright2.capabilities.registry import CATALOG
from bright2.capabilities.registry import describe
from bright2.capabilities.registry import validate_call
from bright2.contracts import CapabilityError
from bright2.contracts import dumps
from bright2.contracts import failure
from bright2.contracts import identifier
from bright2.contracts import loads
from bright2.contracts import result


EXIT_CODES = {"succeeded": 0, "observed": 0, "planned": 0, "rejected": 2, "failed": 1,
              "unknown": 3, "running": 3, "not_implemented": 4}


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise CapabilityError("CLI_ARGUMENTS", message)


def parser():
    p = Parser(description=__doc__)
    commands = p.add_subparsers(dest="command", required=True)
    commands.add_parser("list")
    commands.add_parser("describe").add_argument("capability")
    commands.add_parser("doctor")
    case = commands.add_parser('case1').add_subparsers(dest='case_operation', required=True)
    case.add_parser('template')
    setup = case.add_parser('setup')
    setup.add_argument('--session', required=True)
    setup.add_argument('--input-file', type=Path, help='Measured Case 1 profile only; default config.local.json case1 section')
    setup.add_argument('--cup-observation', help='Omit both observation options to acquire fresh poses during setup')
    setup.add_argument('--die-observation')
    setup.add_argument('--operator', required=True)
    setup.add_argument('--scene-confirmed', action='store_true', required=True)
    setup.add_argument('--hands-empty', action='store_true', required=True)
    setup.add_argument('--white-confirmed', action='store_true', required=True)
    setup.add_argument('--horizontal-support-confirmed', action='store_true', required=True,
                       help='Cup and die rest on a common level surface parallel to base_link XY')
    for operation in ('status', 'preview', 'plan', 'confirm'):
        sub = case.add_parser(operation)
        sub.add_argument('--session', required=True)
        sub.add_argument('--task', required=True)
        if operation != 'status': sub.add_argument('--operator', required=True)
        if operation in ('preview', 'plan'): sub.add_argument('--scene-unchanged', action='store_true', required=True)
        if operation == 'confirm':
            sub.add_argument('--step', required=True)
            sub.add_argument('--check', required=True)
            outcome = sub.add_mutually_exclusive_group(required=True)
            outcome.add_argument('--passed', action='store_true')
            outcome.add_argument('--failed', action='store_true')
    move = case.add_parser('execute')
    move.add_argument('--session', required=True)
    move.add_argument('--plan', required=True)
    move.add_argument('--request-id', required=True)
    move.add_argument('--execute', action='store_true', required=True)
    call = commands.add_parser("call")
    call.add_argument("capability")
    call.add_argument("--session")
    inputs = call.add_mutually_exclusive_group()
    inputs.add_argument("--input", default="{}", help="JSON object")
    inputs.add_argument("--input-file", type=Path)
    call.add_argument("--execute", action="store_true")
    call.add_argument("--request-id")
    call.add_argument("--wait-seconds", type=float, default=300.)
    session = commands.add_parser("session").add_subparsers(dest="operation", required=True)
    session.add_parser("start").add_argument("--allow-motion", action="store_true")
    for name in ("status", "stop", "close"):
        operation = session.add_parser(name)
        operation.add_argument("session_id")
        operation.add_argument("--request-id")
        if name == "close":
            operation.add_argument("--object-supported", action="store_true")
    request = commands.add_parser("request").add_subparsers(dest="operation", required=True).add_parser("status")
    request.add_argument("session_id")
    request.add_argument("request_id")
    return p


def dispatch(args, request):
    if args.command == 'case1':
        return case1_dispatch(args, request)
    if args.command == "list":
        fields = ("name", "description", "implementation", "effect", "requires_session", "requires_execute", "validation")
        return result(request, data={"capabilities": [{k: c[k] for k in fields} for c in CATALOG.values()],
                                     "detail_command": "bash tools/agent.sh describe CAPABILITY"})
    if args.command == "describe":
        return result(request, data=describe(args.capability))
    # Pending capabilities return without importing ROS, Docker or private settings.
    if args.command == "call":
        request.update(capability=args.capability, input=loads(args.input_file.read_bytes() if args.input_file else args.input),
                       execute=args.execute)
        cap = validate_call(args.capability, request["input"], args.execute)
        if args.execute and args.request_id is None:
            raise CapabilityError("REQUEST_ID_REQUIRED", "Motion needs an explicit --request-id for later query/deduplication")
        if not args.session:
            raise CapabilityError("SESSION_REQUIRED", "Start a session first and pass --session")
        if not math.isfinite(args.wait_seconds) or not 0 <= args.wait_seconds <= 600:
            raise CapabilityError("INVALID_INPUT", "wait-seconds must be finite and within 0..600")
        import bright2.agent.client as host
        if cap["handler"] == "perception":
            return host.locate_object(args.session, request)
        return host.call_session(args.session, request, wait_s=args.wait_seconds)
    import bright2.agent.client as host
    if args.command == "doctor":
        return result(request, data=host.doctor())
    if args.command == "request":
        identifier(args.request_id)
        return host.query(host.descriptor(args.session_id), args.request_id)
    if args.operation == "start":
        return result(request, data=host.start_session(allow_motion=args.allow_motion))
    if args.operation == "status":
        return host.session_status(args.session_id)
    request.update(capability="session." + args.operation, execute=False, input={})
    if args.operation == "close":
        request["input"] = {"object_supported": args.object_supported}
    return host.call_session(args.session_id, request)


def case1_dispatch(args, request):
    """Thin, sequential convenience calls; no implicit execution/confirmation loop."""
    from bright2.contracts import validate, obj, ID, SHA, POINT
    from bright2.capabilities.task import PROFILE_SCHEMA
    if args.case_operation == 'template':
        return result(request, data={
            'note': 'Fill every null from measured geometry, not example coordinates. Save data.config as case1 input or config.local.json case1.',
            'config': {'calibration_id': None,
                       'profile': {key: None for key in PROFILE_SCHEMA['properties']}}})
    import bright2.agent.client as host
    def invoke(name, inputs, *, execute=False, request_id=None):
        cap = validate_call(name, inputs, execute)
        req = {'capability': name, 'input': inputs, 'execute': execute,
               'request_id': request_id or 'c1-'+uuid.uuid4().hex}
        return host.call_session(args.session, req)
    if args.case_operation == 'setup':
        from bright2 import ROOT
        config = loads(args.input_file.read_bytes()) if args.input_file else loads((ROOT / 'config.local.json').read_bytes()).get('case1')
        schema = obj({'calibration_id': SHA, 'profile': PROFILE_SCHEMA}, ['calibration_id', 'profile'])
        validate(config, schema, 'case1')
        identifier(args.operator)
        if bool(args.cup_observation) != bool(args.die_observation):
            raise CapabilityError('INVALID_INPUT', 'Supply both observation IDs or neither')
        if not args.cup_observation:
            for obj_name, attribute in (('dice_cup', 'cup_observation'), ('white_die', 'die_observation')):
                observation_request = {'request_id': 'c1-observe-'+uuid.uuid4().hex,
                    'capability': 'perception.locate_object', 'input': {'object': obj_name, 'require_depth': True}, 'execute': False}
                observed = host.locate_object(args.session, observation_request)
                if observed['status'] != 'observed': return observed
                setattr(args, attribute, observed['data']['observation_id'])
        white = invoke('dice.select_white', {'observation_id': args.die_observation,
                                            'operator': args.operator, 'white_confirmed': args.white_confirmed})
        if white['status'] != 'observed': return white
        return invoke('task.case1.start', {'calibration_id': config['calibration_id'],
            'horizontal_support_confirmed': args.horizontal_support_confirmed,
            'cup_observation_id': args.cup_observation, 'die_observation_id': args.die_observation,
            'operator': args.operator, 'profile': config['profile'],
            'scene_confirmed': args.scene_confirmed, 'hands_empty': args.hands_empty})
    if args.case_operation == 'execute':
        return invoke('task.case1.execute', {'plan_id': args.plan}, execute=args.execute, request_id=args.request_id)
    inputs = {'task_id': args.task}
    if args.case_operation in ('preview', 'plan'):
        inputs.update(operator=args.operator, scene_unchanged=args.scene_unchanged)
    if args.case_operation == 'confirm':
        inputs.update(operator=args.operator, step=args.step, check=args.check, passed=args.passed)
        name = 'grasp.verify' if args.step in ('close', 'lift') else 'task.case1.confirm'
        return invoke(name, inputs)
    return invoke('task.case1.'+args.case_operation, inputs)


def main(argv=None):
    request = {"request_id": "r-" + uuid.uuid4().hex, "capability": "cli"}
    try:
        args = parser().parse_args(argv)
        if getattr(args, "request_id", None) is not None:
            request["request_id"] = identifier(args.request_id)
        with redirect_stdout(sys.stderr):
            response = dispatch(args, request)
    except CapabilityError as exc:
        response = failure(request, exc, executed=None if exc.status == "unknown" else False)
    except KeyboardInterrupt:
        response = result(request, "unknown", executed=None,
            error={"code": "CLIENT_INTERRUPTED", "message": "Client interruption does not prove robot stop; query request/session or request session.stop"})
    except Exception as exc:
        response = failure(request, CapabilityError("CLIENT_ERROR", type(exc).__name__, status="unknown"), executed=None)
    print(dumps(response))
    return EXIT_CODES.get(response["status"], 1)


if __name__ == "__main__":
    raise SystemExit(main())
