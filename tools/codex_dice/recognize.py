#!/usr/bin/env python3
"""Read one frozen dice image through a new, structured Codex conversation."""

import argparse
import base64
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from PIL import Image


MODEL = "gpt-6-astra"
REASONING_EFFORT = "xhigh"
SERVICE_TIER = "fast"
ASSETS = Path(__file__).resolve().parent


def validate_result(result, targets):
    """Enforce the requested JSON shape and target identity, without quality gates."""
    if not isinstance(result, dict) or set(result) != {"dice"} or not isinstance(result["dice"], list):
        raise ValueError("Codex result must contain the dice array")
    indices = []
    for item in result["dice"]:
        if not isinstance(item, dict) or set(item) != {"index", "value", "reason"}:
            raise ValueError("Each Codex result must contain index, value and reason")
        if type(item["index"]) is not int or not isinstance(item["reason"], str):
            raise ValueError("Codex result has invalid index or reason types")
        value = item["value"]
        if value is not None and (type(value) is not int or value not in (1, 2, 3, 4, 5, 6)):
            raise ValueError("Codex dice value must be an integer from 1 to 6, or null")
        indices.append(item["index"])
    if sorted(indices) != sorted(target["index"] for target in targets):
        raise ValueError("Codex must return each requested target exactly once")


def recognize(request, codex, directory):
    targets = request["targets"]
    image_path = directory / "head.jpg"
    image_path.write_bytes(base64.b64decode(request["image_base64"], validate=True))
    images = [image_path]
    with Image.open(image_path) as original:
        for target in targets:
            x1, y1, x2, y2 = target["bbox_xyxy"]
            padding = max(x2 - x1, y2 - y1) / 2
            box = (
                max(0, math.floor(x1 - padding)), max(0, math.floor(y1 - padding)),
                min(original.width, math.ceil(x2 + padding)), min(original.height, math.ceil(y2 + padding)),
            )
            crop = original.crop(box)
            enlarged = crop.resize((crop.width * 12, crop.height * 12), Image.Resampling.NEAREST)
            crop_path = directory / f"target-{target['index']}.png"
            enlarged.save(crop_path)
            images.append(crop_path)

    prompt = (ASSETS / "prompt.txt").read_text() + "\n本次目标：\n" + json.dumps(targets, ensure_ascii=False)
    (directory / "prompt.txt").write_text(prompt)
    schema_path = directory / "result.schema.json"
    schema_path.write_bytes((ASSETS / "result.schema.json").read_bytes())
    output_path = directory / "model-result.json"
    command = [
        codex, "exec", "--ignore-user-config", "--ephemeral", "--skip-git-repo-check",
        "--sandbox", "read-only", "--model", MODEL,
        "-c", f'model_reasoning_effort="{REASONING_EFFORT}"',
        "-c", f'service_tier="{SERVICE_TIER}"',
        "-c", 'approval_policy="never"', "-c", 'web_search="disabled"',
        "--disable", "shell_tool", "--disable", "apps", "--disable", "plugins",
        "--disable", "image_generation", "--disable", "browser_use",
        "--cd", str(directory), "--output-schema", str(schema_path),
        "--output-last-message", str(output_path), "--json", "--color", "never",
    ]
    for image in images:
        command.extend(["--image", str(image)])
    command.append("-")
    metadata = {
        "model": MODEL, "reasoning_effort": REASONING_EFFORT, "service_tier": SERVICE_TIER,
        "targets": targets, "command": command,
    }
    (directory / "request.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
    with (directory / "events.jsonl").open("w") as events, (directory / "stderr.log").open("w") as errors:
        process = subprocess.Popen(
            command, stdin=subprocess.PIPE, stdout=events, stderr=errors,
            text=True, encoding="utf-8", start_new_session=True,
        )
        try:
            process.communicate(prompt)
        except BaseException:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait()
            raise
    if process.returncode:
        raise RuntimeError(f"Codex exited with code {process.returncode}; see {directory / 'stderr.log'}")
    result = json.loads(output_path.read_text())
    validate_result(result, targets)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--codex", required=True, help="Installed Codex CLI executable")
    parser.add_argument("--records", type=Path, default=ASSETS / ".build" / "recognitions")
    args = parser.parse_args()
    args.records.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="dice-", dir=args.records)).resolve()

    def cancel(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, cancel)
    signal.signal(signal.SIGHUP, cancel)
    started = time.monotonic()
    response = {
        "schema_version": 1, "source": "codex", "model": MODEL,
        "reasoning_effort": REASONING_EFFORT, "service_tier": SERVICE_TIER,
        "request_id": directory.name, "record_directory": str(directory),
    }
    try:
        result = recognize(json.load(sys.stdin), args.codex, directory)
        response.update(status="completed", dice=result["dice"])
    except Exception as exc:
        response.update(status="failed", error={"code": "CODEX_DICE_FAILED", "message": str(exc)})
    response["elapsed_s"] = time.monotonic() - started
    (directory / "response.json").write_text(json.dumps(response, ensure_ascii=False, indent=2))
    print(json.dumps(response, ensure_ascii=False), flush=True)
    return 0 if response["status"] == "completed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
