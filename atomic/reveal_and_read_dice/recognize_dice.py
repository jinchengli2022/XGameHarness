"""Capture a head-camera image and recognize dice from that same observation."""

from atomic.common import StepFailed, call


def recognize_dice(controller, request_id):
    if controller.job["task"] in ("case3", "case4", "case5", "case6"):
        from atomic.reveal_and_read_dice.scored_die import capture_scored_frame
        from bright2.contracts import CapabilityError, atomic_json, failure
        try:
            image = capture_scored_frame(controller, request_id + "-image")
        except CapabilityError as exc:
            failed = failure({"request_id": request_id + "-image", "capability": "observation.capture"}, exc)
            atomic_json(controller.backend.work / "requests" / (request_id + "-image.json"), failed)
            raise StepFailed(failed) from exc
    else:
        image = call(controller, request_id + "-image", "observation.capture", {})
    oid = image["data"]["observation_id"]
    try:
        return call(controller, request_id + "-read", "perception.recognize_dice",
                    {"observation_id": oid, "include_annotated": True})
    except StepFailed as exc:
        exc.reply["data"].update(observation_id=oid, image_artifact=f"observations/{oid}/head.jpg")
        raise
