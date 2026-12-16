# coding: UTF-8
"""
物理モデルと制御則のテスト（ROS なしで実行できる）

  $ python3 -m pytest test/test_model.py      # パッケージのディレクトリで実行
  $ colcon test --packages-select lf_sim       # ROS 2 のワークスペースで実行
"""
import math
import os
import sys

import numpy as np
import pytest

try:
    from lf_sim.model import LFCourse, LFPhysicalModel
    from lf_sim.controller import prs2mtrs
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from lf_sim.model import LFCourse, LFPhysicalModel
    from lf_sim.controller import prs2mtrs

# body_node.py の COURSES と同じ（コース画像，初期位置，シミュレーションでのコースの大きさ [pixel]）
COURSES = {
    '2026': ('course2026.png', (0.19, 0.60, math.pi/2), (960, 480)),
    '2025': ('course2025.png', (0.75, 0.81, 0.0), (640, 360)),
}
FPS = 20.0


def course_path(filename):
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     '..', '..', '..', 'images', filename)
    if os.path.exists(p):
        return p
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('lf_sim'), 'images', filename)


@pytest.fixture(scope='module', params=sorted(COURSES))
def course_and_pose(request):
    filename, pose, size_px = COURSES[request.param]
    return LFCourse(course_path(filename)), pose, size_px


@pytest.fixture(scope='module')
def course(course_and_pose):
    return course_and_pose[0]


def black_distance(course, x, y):
    """ 位置 (x, y) から最も近い黒の画素までの距離 [m] """
    rows, cols = np.nonzero(~course.white)
    col, row = course.to_pixel(x, y)
    return math.sqrt(((cols - col)**2 + (rows - row)**2).min())*course.resolution


def test_turn_direction(course):
    """ 右モータだけを回すと左回り（θ が増加） """
    lf = LFPhysicalModel(course)
    lf.set_pose(0.8, 0.45, 0.0)
    for _ in range(10):
        lf.step((0.0, 1.0), 1/FPS)
    assert lf.pose[2] > 0.0
    assert lf.angular_velocity > 0.0


def test_course_size(course_and_pose):
    """ コース画像（1.25 mm/pixel）を 2.5 mm/pixel に縮小した大きさ """
    course, _, size_px = course_and_pose
    assert (course.width_px, course.height_px) == size_px
    assert course.resolution == pytest.approx(2.5e-3)


def test_initial_pose_on_line(course_and_pose):
    course, pose, _ = course_and_pose
    assert black_distance(course, pose[0], pose[1]) < 0.010


@pytest.mark.parametrize('reverse', [False, True])
def test_line_following(course_and_pose, reverse):
    """ 制御則で60秒間走行し，ライン付近を走り続けること（初期位置の向きと逆向き）
        （ROS のトピック経由と同じく，制御は1ステップ遅れて反映） """
    course, pose, _ = course_and_pose
    lf = LFPhysicalModel(course)
    lf.set_pose(pose[0], pose[1], pose[2] + (math.pi if reverse else 0.0))
    cmd = (0.0, 0.0)
    on_line = 0
    steps = int(60*FPS)
    for _ in range(steps):
        lf.step(cmd, 1/FPS)
        cmd = prs2mtrs(lf.sense())
        x, y, _ = lf.pose
        if black_distance(course, x, y) < 0.030:
            on_line += 1
    assert on_line/steps > 0.8


def test_encoder_tracks_true_rpm(course_and_pose):
    course, pose, _ = course_and_pose
    lf = LFPhysicalModel(course)
    lf.set_pose(*pose)
    meas, true = [], []
    for k in range(int(20*FPS)):
        lf.step((0.5, 0.5), 1/FPS)
        if k > FPS:  # 立ち上がりの1秒を除く
            meas.append(np.mean(lf.read_encoders_rpm()))
            true.append(np.mean(lf.wheels_rpm_true))
    assert abs(np.mean(meas) - np.mean(true)) < 0.05*np.mean(true)
