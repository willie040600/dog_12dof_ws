import cv2
import numpy as np

from robot_dog_agent.vision import (Detection, Seen, Snapshot, box_depth, box_pixels, depth_from_msg,
                                    detection_prompt, encode_jpeg, locate, parse_detections, pixel_to_map,
                                    transform_matrix)

K = np.array([[466.0, 0.0, 320.0], [0.0, 466.0, 240.0], [0.0, 0.0, 1.0]])
OPTICAL = transform_matrix((0.178, 0.0, 0.28), (-0.5, 0.5, -0.5, 0.5))   # dog at the origin facing +x


def test_transform_matrix_optical_frame():
    assert np.allclose(OPTICAL[:3, :3], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    assert np.allclose(OPTICAL[:3, 3], (0.178, 0.0, 0.28)) and np.allclose(OPTICAL[3], (0, 0, 0, 1))


def test_pixel_to_map_centre_and_right():
    assert np.allclose(pixel_to_map(320, 240, 2.0, K, OPTICAL), (2.178, 0.0))
    assert np.allclose(pixel_to_map(320 + 466, 240, 2.0, K, OPTICAL), (2.178, -2.0))   # image right = robot's right


def test_box_pixels():
    assert box_pixels((250, 500, 750, 1000), 640, 480) == (320, 120, 640, 360)


def test_box_depth_uses_the_middle():
    depth = np.full((480, 640), 9.0, np.float32)
    depth[180:300, 240:400] = 2.0                         # the middle half of the box (160..480, 120..360)
    assert box_depth(depth, (160, 120, 480, 360)) == 2.0


def test_box_depth_rejects_far_and_empty():
    box = (160, 120, 480, 360)
    assert box_depth(np.full((480, 640), np.inf, np.float32), box) is None
    assert box_depth(np.full((480, 640), 6.0, np.float32), box) is None
    sparse = np.full((480, 640), np.inf, np.float32)
    sparse[240, 300:310] = 2.0                            # 10 valid pixels only
    assert box_depth(sparse, box) is None


def snapshot(depth):
    return Snapshot(bytes(640 * 480 * 3), 640, 480, depth, K, OPTICAL)


def test_locate():
    depth = np.full((480, 640), np.inf, np.float32)
    depth[200:280, 280:360] = 2.0
    found = locate([Detection('沙發', (375, 375, 625, 625)), Detection('窗戶', (0, 0, 100, 100))], snapshot(depth))
    assert len(found) == 1 and found[0].name == '沙發'
    u0, _, u1, _ = box_pixels((375, 375, 625, 625), 640, 480)
    assert np.allclose((found[0].x, found[0].y, found[0].distance), (2.178, 0.0, 2.0), atol=1e-6)
    assert abs(found[0].width - (u1 - u0) * 2.0 / 466.0) < 1e-9
    assert isinstance(found[0], Seen)


def test_parse_detections():
    text = '[{"label": "沙發", "box_2d": [100, 200, 300, 400]}]'
    assert parse_detections(text) == [Detection('沙發', (100, 200, 300, 400))]


def test_parse_detections_tolerates_mess():
    text = ('好的：```json\n[{"label": "沙發", "box_2d": [100, 200, 300, 400]},'
            ' {"box_2d": [1, 2, 3, 4]}, {"label": "桌子", "box_2d": [1, 2, 3]},'
            ' {"label": "平板", "box_2d": [5, 5, 5, 9]}, {"label": "櫃子", "box_2d": [-5, 0, 1200, 900]}]\n```')
    assert parse_detections(text) == [Detection('沙發', (100, 200, 300, 400)), Detection('櫃子', (0, 0, 1000, 900))]
    for text in ('no objects', '[]', 'not json [1,', '{"label": "x"}', '[1, 2, "a"]'):
        assert parse_detections(text) == [], text


def test_detection_prompt():
    plain, target = detection_prompt(), detection_prompt('洗衣機')
    for prompt in (plain, target):
        assert 'box_2d' in prompt and '1000' in prompt and 'label' in prompt
    assert '洗衣機' in target and '洗衣機' not in plain
    assert 'walls' in plain and 'floor' in plain                 # the room itself is not a thing to remember


def test_depth_from_msg():
    two = np.array([1.5, 2.5], np.float32).tobytes()
    assert np.allclose(depth_from_msg('32FC1', 2, 1, 8, two), [[1.5, 2.5]])
    mm = np.array([1500, 0], np.uint16).tobytes()
    assert np.allclose(depth_from_msg('16UC1', 2, 1, 4, mm), [[1.5, 0.0]])
    padded = two + b'\x00' * 4 + two + b'\x00' * 4
    assert np.allclose(depth_from_msg('32FC1', 2, 2, 12, padded), [[1.5, 2.5], [1.5, 2.5]])
    assert depth_from_msg('rgb8', 2, 1, 6, bytes(6)) is None and depth_from_msg('32FC1', 2, 2, 8, two) is None


def test_encode_jpeg_round_trip():
    rgb = bytes([255, 0, 0]) * 8
    picture = cv2.imdecode(np.frombuffer(encode_jpeg(rgb, 4, 2), np.uint8), cv2.IMREAD_COLOR)
    assert picture.shape == (2, 4, 3)
    b, g, r = picture[0, 0]
    assert r > 200 and g < 60 and b < 60


# --- final review: see-through furniture ---

import os  # noqa: E402

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')


def test_box_depth_takes_the_near_side():
    depth = np.full((480, 640), 4.0, np.float32)          # the wall behind
    depth[180:300, 240:290] = 1.5                          # a chair's back filling ~30 % of the box's middle
    assert abs(box_depth(depth, (160, 120, 480, 360)) - 1.5) < 1e-6


def test_a_chair_seen_through_lands_on_the_chair():
    # recorded in the simulator from the start: Gemini's box around a dining chair, mostly the far wall behind it
    z = np.load(os.path.join(DATA, 'chair_through.npz'))
    u0, v0 = z['offset']
    pixels = box_pixels(tuple(z['box']), 640, 480)
    crop_pixels = (pixels[0] - u0, pixels[1] - v0, pixels[2] - u0, pixels[3] - v0)
    distance = box_depth(z['depth'], crop_pixels)
    x, y = pixel_to_map((pixels[0] + pixels[2]) / 2.0, (pixels[1] + pixels[3]) / 2.0, distance, z['K'], z['T'])
    assert 1.57 - 0.1 <= x <= 2.03 + 0.1 and -0.15 - 0.1 <= y <= 0.30 + 0.1   # DiningChair_1's footprint (USD)


def test_xyxy_order_for_models_that_answer_x_first():
    text = '[{"label": "沙發", "bbox_2d": [200, 100, 400, 300]}]'
    assert parse_detections(text, order='xyxy') == [Detection('沙發', (100, 200, 300, 400))]
    assert parse_detections(text) == []          # the default order reads box_2d only
    both = '[{"label": "沙發", "box_2d": [200, 100, 400, 300]}]'
    assert parse_detections(both, order='xyxy') == [Detection('沙發', (100, 200, 300, 400))]  # either key is read
    prompt = detection_prompt('洗衣機', order='xyxy')
    assert 'bbox_2d' in prompt and 'x1, y1, x2, y2' in prompt and 'ymin' not in prompt and '洗衣機' in prompt
    assert 'bbox_2d' in detection_prompt(order='xyxy')
    assert 'ymin' in detection_prompt() and 'x1' not in detection_prompt()


# --- pairing a colour picture with a depth image ---

def test_nearest_depth_picks_the_closest_stamp_within_the_tolerance():
    from robot_dog_agent.vision import nearest_depth
    depths = [(10.00, 'a'), (10.06, 'b'), (10.12, 'c')]
    assert nearest_depth(10.07, depths, 0.25) == 'b'
    assert nearest_depth(10.12, depths, 0.25) == 'c'
    assert nearest_depth(10.30, depths, 0.25) == 'c'          # 0.18 s later than the newest depth: still a pair
    assert nearest_depth(10.40, depths, 0.25) is None          # 0.28 s: too old
    assert nearest_depth(9.80, depths, 0.25) == 'a'            # a depth image from slightly later also pairs
    assert nearest_depth(1.0, [], 0.25) is None


def test_the_depth_stamps_the_simulator_gives_pair_with_the_default_tolerance():
    """Measured 2026-12-18 with both dogs' cameras: the newest depth image is 0.06-0.24 s older than the colour
    image (0.0 only in 60% of the pictures), so 0.05 s failed 40% of the snapshots with a stream that was fine."""
    from robot_dog_agent.vision import PAIR_TOLERANCE, nearest_depth
    for lag in (0.0, 0.06, 0.12, 0.18, 0.24):
        assert nearest_depth(100.0 + lag, [(100.0, 'depth')], PAIR_TOLERANCE) == 'depth', lag
