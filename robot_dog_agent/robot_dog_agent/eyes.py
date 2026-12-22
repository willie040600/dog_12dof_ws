"""Look through the camera, ask the model what is there, remember where (spec 2026-11-18, 4.1). Plain Python.

snap() -> vision.Snapshot or None (camera_feed.CameraFeed.snapshot in the window); ask_image(prompt, jpeg) -> the
model's text (gemini.GeminiClient.ask_image); memory: an objects.ObjectMemory.
"""
import time

from robot_dog_agent import vision


class Eyes:
    def __init__(self, snap, ask_image, memory, box_order='yxyx', picture_tries=4, picture_wait=0.4,
                 ask_again=False):
        """box_order: how the model writes a box, 'yxyx' (Gemini) or 'xyxy' (a Qwen-based local model).
        A picture that is not there yet (the depth image lags the colour one while two dogs run in one process) is
        asked for up to picture_tries times, picture_wait s apart; the robot stands still, so a later one is as good.
        ask_again: a 'no' about the target is not taken at its word, see _detect."""
        self.snap, self.ask_image, self.memory, self.box_order = snap, ask_image, memory, box_order
        self.picture_tries, self.picture_wait, self.ask_again = picture_tries, picture_wait, ask_again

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
        seen = vision.locate(self._detect(target, jpeg), picture)
        for thing in seen:
            self.memory.add(thing)
        return seen

    def _detect(self, target, jpeg):
        """The Detections in the picture. With ask_again a 'no' about the target is asked again, and two times yes
        after it is a yes. Measured with Ternary Bonsai 2.5 27B (2026-12-22): a washing machine in full view is
        overlooked in 2.2% of 320 looks instead of 6.3%. If any yes counted, more look-alikes would pass: the washing
        machine as the oven asked for in 37%, against 25% this way and 21% with one question. The same picture again
        takes 0.2 s: the server keeps it."""
        def ask():
            answer = self.ask_image(vision.detection_prompt(target, self.box_order), jpeg)
            return vision.parse_detections(answer, self.box_order)
        found = ask()
        if found or not target or not self.ask_again:
            return found
        return ask() and ask()
