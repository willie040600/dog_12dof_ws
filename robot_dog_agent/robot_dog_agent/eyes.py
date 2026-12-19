"""Look through the camera, ask the model what is there, remember where (spec 2026-11-18, 4.1). Plain Python.

snap() -> vision.Snapshot or None (camera_feed.CameraFeed.snapshot in the window); ask_image(prompt, jpeg) -> the
model's text (gemini.GeminiClient.ask_image); memory: an objects.ObjectMemory.
"""
import time

from robot_dog_agent import vision


class Eyes:
    def __init__(self, snap, ask_image, memory, box_order='yxyx', picture_tries=4, picture_wait=0.4):
        """box_order: how the model writes a box, 'yxyx' (Gemini) or 'xyxy' (a Qwen-based local model).
        A picture that is not there yet (the depth image lags the colour one while two dogs run in one process) is
        asked for up to picture_tries times, picture_wait s apart; the robot stands still, so a later one is as good."""
        self.snap, self.ask_image, self.memory, self.box_order = snap, ask_image, memory, box_order
        self.picture_tries, self.picture_wait = picture_tries, picture_wait

    def look(self, target=None):
        """The things seen in one picture (only `target` when given), each also added to the memory.
        The robot must be standing still. RuntimeError without a picture; the model's errors pass through."""
        picture = self.snap()
        for _ in range(self.picture_tries - 1):
            if picture is not None:
                break
            time.sleep(self.picture_wait)
            picture = self.snap()
        if picture is None:
            raise RuntimeError('no camera image yet')
        jpeg = vision.encode_jpeg(picture.rgb, picture.width, picture.height)
        answer = self.ask_image(vision.detection_prompt(target, self.box_order), jpeg)
        seen = vision.locate(vision.parse_detections(answer, self.box_order), picture)
        for thing in seen:
            self.memory.add(thing)
        return seen
