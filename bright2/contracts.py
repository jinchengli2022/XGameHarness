"""Small, dependency-free JSON contract shared by host, session and discovery."""
import hashlib
import json
import math
import os
from pathlib import Path
import re

SCHEMA_VERSION = 1

ID_PATTERN = r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}"
TERMINAL = {"succeeded", "observed", "planned", "rejected", "failed", "unknown", "not_implemented"}


class CapabilityError(Exception):
    def __init__(self, code, message, *, status="rejected", data=None):
        super().__init__(message)
        self.code, self.status, self.data = code, status, data or {}


class Cancelled(RuntimeError):
    """Cooperative cancellation at a ROS spin/check boundary."""


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch(ID_PATTERN, value):
        raise CapabilityError("INVALID_ID", "ID must be 1..80 ASCII letters, digits, _ or -, beginning with a letter/digit")
    return value


def dumps(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True)


def loads(value):
    def invalid(_):
        raise ValueError("non-finite JSON number")
    return json.loads(value, parse_constant=invalid)


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "w", encoding="utf-8", opener=lambda p, flags: os.open(p, flags, 0o600)) as out:
        out.write(dumps(value) + "\n")
        out.flush()
        os.fsync(out.fileno())
    temporary.replace(path)


def fingerprint(request):
    return hashlib.sha256(dumps(request).encode()).hexdigest()


def result(request, status="succeeded", *, data=None, error=None, executed=False, checks=None):
    return {"schema_version": SCHEMA_VERSION, "request_id": request.get("request_id"),
            "capability": request.get("capability"), "status": status, "executed": executed,
            "checks": checks or {}, "data": data or {}, "error": error}


def failure(request, exc, *, executed=False):
    return result(request, exc.status, error={"code": exc.code, "message": str(exc)},
                  data=exc.data, executed=executed)


def validate(value, schema, path="input"):
    """Validate the deliberately small JSON Schema subset used by the catalog."""
    kind = schema.get("type")
    valid_type = {"object": lambda: isinstance(value, dict), "array": lambda: isinstance(value, list),
                  "string": lambda: isinstance(value, str), "boolean": lambda: type(value) is bool,
                  "number": lambda: type(value) in (int, float) and math.isfinite(value),
                  "integer": lambda: type(value) is int}.get(kind)
    if valid_type is None or not valid_type():
        raise CapabilityError("INVALID_INPUT", path + ": expected " + str(kind))
    if "enum" in schema and value not in schema["enum"]:
        raise CapabilityError("INVALID_INPUT", path + ": value is not in the documented enum")
    if kind == "object":
        properties = schema.get("properties", {})
        if set(schema.get("required", [])) - set(value):
            raise CapabilityError("INVALID_INPUT", path + ": missing required field(s)")
        if schema.get("additionalProperties", False) is False and set(value) - set(properties):
            raise CapabilityError("INVALID_INPUT", path + ": unknown field(s)")
        for key, item in value.items():
            if key in properties:
                validate(item, properties[key], path + "." + key)
    elif kind == "array":
        if not schema.get("minItems", 0) <= len(value) <= schema.get("maxItems", 10000):
            raise CapabilityError("INVALID_INPUT", path + ": invalid array length")
        for item in value:
            validate(item, schema["items"], path + "[]")
    elif kind in ("integer", "number"):
        if value < schema.get("minimum", -math.inf) or value > schema.get("maximum", math.inf):
            raise CapabilityError("INVALID_INPUT", path + ": outside allowed range")
    elif kind == "string":
        if not schema.get("minLength", 0) <= len(value) <= schema.get("maxLength", 4096):
            raise CapabilityError("INVALID_INPUT", path + ": invalid string length")
        if "pattern" in schema and not re.fullmatch(schema["pattern"], value):
            raise CapabilityError("INVALID_INPUT", path + ": invalid string format")


def request_envelope(value):
    validate(value, {"type": "object", "required": ["request_id", "capability", "input", "execute"],
                    "properties": {"request_id": {"type": "string", "pattern": ID_PATTERN},
                                   "capability": {"type": "string", "maxLength": 80},
                                   "input": {"type": "object", "additionalProperties": True},
                                   "execute": {"type": "boolean"}}}, "request")
    return value


def obj(properties=None, required=()):
    return {"type": "object", "properties": properties or {}, "required": list(required), "additionalProperties": False}

def enum(*values):
    return {"type": "string", "enum": list(values)}

NUMBER = {"type": "number"}

POINT = {"type": "array", "items": NUMBER, "minItems": 3, "maxItems": 3}

MATRIX = {"type": "array", "items": {"type": "array", "items": NUMBER, "minItems": 4, "maxItems": 4}, "minItems": 4, "maxItems": 4}

ID = {"type": "string", "pattern": ID_PATTERN}

BOOL = {"type": "boolean"}

FRAME = enum("head_camera", "left_neutral", "right_neutral")

SHA = {"type": "string", "pattern": "[a-f0-9]{64}"}


def capability(name, description, effect, schema, *, source, checks, limitations):
    """Domain-owned metadata for implemented, session-bound capabilities."""
    return dict(name=name, description=description, implementation="available", effect=effect,
                handler="session", input_schema=schema, requires_session=True,
                requires_execute=effect == "motion", source=source, success_checks=checks,
                limitations=limitations, validation="offline_tests; physical acceptance pending: docs/STATUS.md")
