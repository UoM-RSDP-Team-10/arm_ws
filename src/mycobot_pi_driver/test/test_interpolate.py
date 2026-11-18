import pytest

pytest.importorskip("control_msgs")
from mycobot_pi_driver.driver_node import interpolate, keypoints, stream_speed_for  # noqa: E402

PTS = [(0.0, [0.0, 0.0]), (1.0, [1.0, -1.0]), (3.0, [3.0, -1.0])]


def test_clamps_to_ends():
    assert interpolate(PTS, -1.0) == [0.0, 0.0]
    assert interpolate(PTS, 10.0) == [3.0, -1.0]


def test_linear_between_points():
    assert interpolate(PTS, 0.5) == pytest.approx([0.5, -0.5])
    assert interpolate(PTS, 2.0) == pytest.approx([2.0, -1.0])


def test_stream_speed_follows_the_fastest_joint():
    import math
    step = math.radians(0.6)  # 0.6 deg in 0.1 s = 6 deg/s
    assert stream_speed_for([0, 0], [step, 0.0], 0.1, 0.2, 1, 15) == 1     # 6 deg/s -> 1.2 -> 1
    assert stream_speed_for([0, 0], [step, -2 * step], 0.1, 0.2, 1, 15) == 2  # 12 deg/s -> 2.4 -> 2


def test_stream_speed_is_limited():
    assert stream_speed_for([0.0], [0.0], 0.1, 0.2, 1, 15) == 1
    assert stream_speed_for([0.0], [1.0], 0.1, 0.2, 1, 15) == 15


def test_keypoints_straight_line_keeps_ends_or_one_per_second():
    line = [(0.1 * k, [0.01 * k, -0.02 * k]) for k in range(31)]  # 3 s, straight in joint space
    assert keypoints(line, 0.01, 0.0) == [0, 30]
    assert keypoints(line, 0.01, 1.0) == [0, 10, 20, 30]


def test_keypoints_keep_the_corner():
    corner = [(0.1 * k, [0.1 * min(k, 10), 0.1 * max(0, k - 10)]) for k in range(21)]
    assert keypoints(corner, 0.01, 0.0) == [0, 10, 20]
