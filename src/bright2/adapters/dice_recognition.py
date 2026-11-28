"""Call the team server's dice service with a captured head-camera image."""
import subprocess

from bright2.adapters.docker import run
from bright2.contracts import CapabilityError
from bright2.contracts import loads


def request_dice(image, *, include_annotated=False):
    if not image.startswith(b"\xff\xd8"):
        raise CapabilityError("IMAGE_FORMAT_CHANGED", "Expected a head-camera JPEG")
    annotate = "true" if include_annotated else "false"
    command = (
        "curl --noproxy 127.0.0.1 -fsS --max-time 30 "
        "-F 'file=@-;filename=head.jpg;type=image/jpeg' "
        "http://127.0.0.1:8093/v1/dice/recognize?include_annotated=" + annotate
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
    return data
