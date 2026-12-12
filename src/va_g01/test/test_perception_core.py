"""Testes unitários ao pipeline core de perceção e serialização."""

import json

import numpy as np
import open3d as o3d
import pytest

from va_g01.core.ground import GroundSegmenter
from va_g01.core.obstacles import ObstacleBox, ObstacleDetector
from va_g01.core.preprocessor import PointCloudPreprocessor
from va_g01.core.road_boundaries import (
    RoadBoundaries,
    RoadBoundaryDetector,
    STATE_OK,
    fuse_obstacles_with_boundaries,
)


def _make_pcd(pts: np.ndarray) -> o3d.geometry.PointCloud:
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
    return pcd


def test_preprocessor_filters_ego_and_roi():
    pre = PointCloudPreprocessor(
        x=0.0,
        y=0.0,
        z=0.0,
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        roi_limits=(-2.0, 15.0, -8.0, 8.0, -0.6, 2.2),
        voxel_size=0.0,
        ego_box=(-0.65, 3.15, -0.95, 0.95, -0.35, 1.90),
    )
    pts = np.array(
        [
            [1.0, 0.0, 0.5],   # dentro da ego-box -> removido
            [25.0, 0.0, 0.5],  # fora da ROI -> removido
            [6.0, 1.5, 0.2],   # válido -> mantido
        ],
        dtype=np.float64,
    )
    out = np.asarray(pre.process(pts).points)
    assert out.shape == (1, 3)
    assert np.allclose(out[0], [6.0, 1.5, 0.2])


def test_ground_segmenter_separates_road_and_obstacle():
    xs, ys = np.meshgrid(np.linspace(2.0, 10.0, 20), np.linspace(-3.0, 3.0, 15))
    road = np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, -0.25)])
    obs = np.column_stack(
        [
            np.full(30, 5.0),
            np.linspace(-0.3, 0.3, 30),
            np.linspace(0.2, 1.2, 30),
        ]
    )
    pcd = _make_pcd(np.vstack([road, obs]))

    seg = GroundSegmenter(distance_threshold=0.08, num_iterations=150)
    road_pcd, non_road_pcd, plane = seg.segment(pcd)

    assert plane is not None
    assert plane[2] > 0.95
    assert len(road_pcd.points) >= 250
    assert len(non_road_pcd.points) == len(obs)


def test_obstacle_detector_creates_box():
    rng = np.random.default_rng(0)
    cluster = np.column_stack(
        [
            rng.uniform(5.0, 5.5, 25),
            rng.uniform(-0.2, 0.2, 25),
            rng.uniform(0.0, 1.1, 25),
        ]
    )
    detector = ObstacleDetector(eps=0.55, min_points=6, min_height=0.20)
    boxes = detector.detect(_make_pcd(cluster))

    assert len(boxes) == 1
    assert boxes[0].threat == "high"
    assert 4.8 <= boxes[0].center[0] <= 5.7


def test_road_boundaries_and_obstacle_fusion():
    xs = np.linspace(2.0, 12.0, 40)
    left_wall = np.column_stack([xs, np.full_like(xs, 2.2), np.full_like(xs, 0.5)])
    right_wall = np.column_stack([xs, np.full_like(xs, -2.2), np.full_like(xs, 0.5)])
    walls = _make_pcd(np.vstack([left_wall, right_wall]))
    plane = np.array([0.0, 0.0, 1.0, 0.25], dtype=np.float64)

    detector = RoadBoundaryDetector(x_min=2.0, x_max=12.0)
    bounds = detector.detect(walls, plane_model=plane)

    assert bounds.state == STATE_OK
    assert 3.8 <= bounds.road_width <= 5.0

    in_lane_box = ObstacleBox(
        id=0,
        center=np.array([6.0, 0.1, 0.5]),
        extent=np.array([0.6, 0.6, 1.0]),
        rotation=np.eye(3),
        num_points=20,
        distance=6.0,
        footprint=0.36,
        aspect_ratio=1.6,
        threat="medium",
        yaw=0.0,
        longitudinal=False,
    )
    off_lane_box = ObstacleBox(
        id=1,
        center=np.array([6.0, 3.8, 0.5]),
        extent=np.array([0.6, 0.6, 1.0]),
        rotation=np.eye(3),
        num_points=20,
        distance=7.1,
        footprint=0.36,
        aspect_ratio=1.6,
        threat="high",
        yaw=0.0,
        longitudinal=False,
    )

    closest = fuse_obstacles_with_boundaries([in_lane_box, off_lane_box], bounds)
    assert in_lane_box.threat == "high"
    assert off_lane_box.threat == "low"
    assert closest is not None and abs(closest - 6.0) < 1e-6


def test_fusion_ignored_when_missing_coeffs():
    empty = np.empty((0, 3), dtype=np.float64)
    bounds = RoadBoundaries(
        left_points=empty,
        right_points=empty,
        center_points=empty,
        raw_left_pts=empty,
        raw_right_pts=empty,
    )
    assert fuse_obstacles_with_boundaries([], bounds) is None


def test_json_to_marker_arrays_round_trip():
    pytest.importorskip("visualization_msgs")
    from va_g01.ros_utils.converter import (
        json_to_marker_arrays,
        perception_to_json,
    )

    box = ObstacleBox(
        id=0,
        center=np.array([6.0, 0.1, 0.5]),
        extent=np.array([0.6, 0.6, 1.0]),
        rotation=np.eye(3),
        num_points=20,
        distance=6.0,
        footprint=0.36,
        aspect_ratio=1.6,
        threat="high",
        yaw=0.0,
        longitudinal=False,
    )
    line = np.array([[2.0, 2.0, 0.0], [10.0, 2.0, 0.0]])
    bounds = RoadBoundaries(
        left_points=line,
        right_points=line * np.array([1.0, -1.0, 1.0]),
        center_points=line * np.array([1.0, 0.0, 1.0]),
        raw_left_pts=line,
        raw_right_pts=line * np.array([1.0, -1.0, 1.0]),
        state=STATE_OK,
        status_text="ESTRADA_OK | largura=4.0m",
        road_width=4.0,
    )

    payload = perception_to_json(
        boxes=[box],
        boundaries=bounds,
        spots=[],
        closest_lane_obs=6.0,
        status_text="ESTRADA_OK | largura=4.0m | OBST. VIA 6.0m",
        stamp={"sec": 100, "nanosec": 500},
        frame_id="base_link",
        enable_parking=False,
    )
    parsed = json.loads(payload)
    assert parsed["closest_lane_obstacle_m"] == 6.0
    assert len(parsed["obstacles"]) == 1

    boxes_arr, bounds_arr, scene_arr, parking_arr = json_to_marker_arrays(payload)
    assert parking_arr is None
    assert len(boxes_arr.markers) == 2  # DELETEALL + 1 obstacle
    assert len(bounds_arr.markers) == 5  # DELETEALL + left/right/center + raw
    assert len(scene_arr.markers) == 6  # DELETEALL + 4 road + 1 obstacle
