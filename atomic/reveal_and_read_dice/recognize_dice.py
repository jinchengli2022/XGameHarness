"""Capture a head-camera image and recognize dice from that same observation."""

from atomic.common import call


def recognize_dice(controller, request_id):
    image = call(controller, request_id + "-image", "observation.capture", {})
    return call(controller, request_id + "-read", "perception.recognize_dice",
                {"observation_id": image["data"]["observation_id"], "include_annotated": True})
