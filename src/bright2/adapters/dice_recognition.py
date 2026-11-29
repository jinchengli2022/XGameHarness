"""Call the team server's dice service with a captured head-camera image."""
import base64
import json
import subprocess
import sys

from bright2.adapters.docker import run
from bright2.contracts import CapabilityError
from bright2.contracts import loads


def request_codex(image, targets):
    """Run one image-only Codex conversation through the existing SSH connection."""
    payload = json.dumps({
        "image_base64": base64.b64encode(image).decode("ascii"),
        "targets": targets,
    }).encode("utf-8")
    try:
        response = run(
            ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
             "-o", "ConnectTimeout=6", "team-server",
             "bash /home/zjy/code/harness-codex-dice/run.sh"],
            input=payload, timeout=None, check=False,
        )
    except OSError:
        raise CapabilityError("CODEX_DICE_UNAVAILABLE", "Unable to start the Codex dice fallback",
                              status="failed") from None
    try:
        result = loads(response.stdout)
        status = result["status"]
    except (ValueError, KeyError, TypeError):
        raise CapabilityError("CODEX_DICE_RESPONSE_INVALID", "Codex fallback did not return its JSON result",
                              status="failed", data={"exit_code": response.returncode}) from None
    if response.returncode or status != "completed":
        raise CapabilityError("CODEX_DICE_FAILED", (result.get("error") or {}).get("message", "Codex fallback failed"),
                              status="failed", data={"codex_fallback": result})
    return result


def resolve_uncertain_dice(image, data):
    targets = [{"index": index, "bbox_xyxy": item["bbox_xyxy"]}
               for index, item in enumerate(data["dice"]) if item.get("status") == "uncertain"]
    if not targets:
        return data
    print("[骰子识别] 8094 返回 uncertain，使用同一原图启动 GPT-6-Astra xhigh fast 兜底。",
          file=sys.stderr, flush=True)
    fallback = request_codex(image, targets)
    dice = list(data["dice"])
    for reading in fallback["dice"]:
        index, value = reading["index"], reading["value"]
        dice[index] = dict(
            dice[index], value=value, status="ok" if value is not None else "uncertain",
            recognition_source="codex", codex_reason=reading["reason"],
            uncertainty_reasons=[] if value is not None else ["codex_unreadable"],
        )
    primary = {key: value for key, value in data.items() if key != "annotated_image_base64"}
    recognized = sum(item.get("value") is not None for item in dice)
    result = dict(
        data, dice=dice, primary_recognition=primary, codex_fallback=fallback,
        dice_count=len(dice), recognized_count=recognized, uncertain_count=len(dice) - recognized,
        total_pips=sum(item["value"] for item in dice if item.get("value") is not None),
        status="ok" if recognized == len(dice) else "uncertain",
    )
    if result.get("annotated_image_base64"):
        result["annotated_image_source"] = "dice_service_8094"
    print("[骰子识别] Codex 返回 " + json.dumps(fallback["dice"], ensure_ascii=False),
          file=sys.stderr, flush=True)
    return result


def request_dice(image, *, include_annotated=False):
    if not image.startswith(b"\xff\xd8"):
        raise CapabilityError("IMAGE_FORMAT_CHANGED", "Expected a head-camera JPEG")
    annotate = "true" if include_annotated else "false"
    command = (
        "curl --noproxy 127.0.0.1 -fsS --max-time 30 "
        "-F 'file=@-;filename=head.jpg;type=image/jpeg' "
        "http://127.0.0.1:8094/v1/dice/recognize?include_annotated=" + annotate
    )
    try:
        response = run(
            ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
             "-o", "ConnectTimeout=6", "team-server", command],
            input=image, timeout=40, check=False,
        )
    except subprocess.TimeoutExpired:
        raise CapabilityError("DICE_SERVICE_TIMEOUT", "Dice recognition timed out", status="failed") from None
    except OSError:
        raise CapabilityError("DICE_SERVICE_UNAVAILABLE", "Unable to run SSH to team-server", status="failed") from None
    if response.returncode:
        raise CapabilityError("DICE_SERVICE_UNAVAILABLE", "The SSH or HTTP request failed",
                              status="failed", data={"exit_code": response.returncode})
    try:
        data = loads(response.stdout)
        dice = data["dice"]
        if not isinstance(dice, list):
            raise ValueError
        for item in dice:
            value = item["value"]
            if value is not None and (type(value) is not int or not 1 <= value <= 6):
                raise ValueError
    except (ValueError, KeyError, TypeError):
        raise CapabilityError("DICE_RESPONSE_INVALID", "The service returned an invalid dice result",
                              status="failed") from None
    return resolve_uncertain_dice(image, data)
