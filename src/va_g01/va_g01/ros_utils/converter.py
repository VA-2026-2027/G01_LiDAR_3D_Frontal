import json
from typing import Any

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray


# RGBA por nível de ameaça (Foxglove / RViz2)
_THREAT_COLOR = {
    "high": (1.00, 0.15, 0.15, 0.55),    # vermelho
    "medium": (1.00, 0.55, 0.10, 0.50),  # laranja
    "low": (0.55, 0.55, 0.55, 0.35),     # cinzento
}


def pc2_to_numpy(msg: PointCloud2) -> np.ndarray:
    pts = point_cloud2.read_points_numpy(
        msg, field_names=("x", "y", "z"), skip_nans=True
    )
    return np.asarray(pts, dtype=np.float64)


def o3d_to_pc2(pcd, stamp, frame_id: str) -> PointCloud2:
    header = Header(stamp=stamp, frame_id=frame_id)
    pts = np.asarray(pcd.points, dtype=np.float32)
    return point_cloud2.create_cloud_xyz32(header, pts)


def rotation_matrix_to_quaternion(R: np.ndarray):
    """Converte uma matriz de rotação 3x3 em quaternião (x, y, z, w)."""
    R = np.asarray(R, dtype=np.float64)
    trace = float(R[0, 0] + R[1, 1] + R[2, 2])

    if trace > 0.0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return float(x), float(y), float(z), float(w)


# ---------------------------------------------------------------------------
# Serialização estruturada (contrato entre perception_node e consumidores)
# ---------------------------------------------------------------------------


def _points_to_list(pts) -> list[list[float]]:
    if pts is None or len(pts) == 0:
        return []
    return [[float(p[0]), float(p[1]), float(p[2])] for p in pts]


def _box_to_dict(box) -> dict[str, Any]:
    if isinstance(box, dict):
        return box
    qx, qy, qz, qw = rotation_matrix_to_quaternion(box.rotation)
    return {
        "id": int(box.id),
        "center": [float(box.center[0]), float(box.center[1]), float(box.center[2])],
        "extent": [float(box.extent[0]), float(box.extent[1]), float(box.extent[2])],
        "yaw": float(box.yaw),
        "quaternion": [qx, qy, qz, qw],
        "distance_m": float(box.distance),
        "footprint_m2": float(box.footprint),
        "aspect_ratio": float(box.aspect_ratio),
        "num_points": int(box.num_points),
        "longitudinal": bool(box.longitudinal),
        "threat": str(box.threat),
    }


def _boundaries_to_dict(boundaries) -> dict[str, Any]:
    if isinstance(boundaries, dict):
        return boundaries
    return {
        "state": str(boundaries.state),
        "status_text": str(boundaries.status_text),
        "width_m": float(boundaries.road_width),
        "left_estimated": bool(boundaries.left_estimated),
        "right_estimated": bool(boundaries.right_estimated),
        "left_coeffs": (
            [float(c) for c in boundaries.left_coeffs]
            if boundaries.left_coeffs is not None
            else None
        ),
        "right_coeffs": (
            [float(c) for c in boundaries.right_coeffs]
            if boundaries.right_coeffs is not None
            else None
        ),
        "left_points": _points_to_list(boundaries.left_points),
        "right_points": _points_to_list(boundaries.right_points),
        "center_points": _points_to_list(boundaries.center_points),
        "raw_left_points": _points_to_list(boundaries.raw_left_pts),
        "raw_right_points": _points_to_list(boundaries.raw_right_pts),
    }


def _spot_to_dict(spot) -> dict[str, Any]:
    if isinstance(spot, dict):
        return spot
    return {
        "id": int(spot.id),
        "side": str(spot.side),
        "x_start": float(spot.x_start),
        "x_end": float(spot.x_end),
        "length_m": float(spot.length),
        "width_m": float(spot.width),
        "center": [float(spot.center[0]), float(spot.center[1]), float(spot.center[2])],
        "corners": _points_to_list(spot.corners),
        "ground_points": int(spot.ground_points),
    }


def perception_to_dict(
    boxes,
    boundaries,
    spots,
    closest_lane_obs: float | None,
    status_text: str,
    stamp,
    frame_id: str,
    enable_parking: bool = False,
) -> dict[str, Any]:
    """Serializa o resultado completo de um frame de perceção para dicionário."""
    sec = int(stamp["sec"]) if isinstance(stamp, dict) else int(stamp.sec)
    nanosec = int(stamp["nanosec"]) if isinstance(stamp, dict) else int(stamp.nanosec)
    road_dict = _boundaries_to_dict(boundaries)
    return {
        "stamp": {"sec": sec, "nanosec": nanosec},
        "frame_id": str(frame_id),
        "state": road_dict["state"],
        "status_text": str(status_text),
        "closest_lane_obstacle_m": (
            float(closest_lane_obs) if closest_lane_obs is not None else None
        ),
        "road": road_dict,
        "obstacles": [_box_to_dict(b) for b in boxes],
        "enable_parking": bool(enable_parking),
        "parking_spots": [_spot_to_dict(s) for s in spots],
    }


def perception_to_json(
    boxes,
    boundaries,
    spots,
    closest_lane_obs: float | None,
    status_text: str,
    stamp,
    frame_id: str,
    enable_parking: bool = False,
) -> str:
    """Serializa o resultado completo de um frame de perceção em JSON."""
    data = perception_to_dict(
        boxes=boxes,
        boundaries=boundaries,
        spots=spots,
        closest_lane_obs=closest_lane_obs,
        status_text=status_text,
        stamp=stamp,
        frame_id=frame_id,
        enable_parking=enable_parking,
    )
    return json.dumps(data, separators=(",", ":"))


# ---------------------------------------------------------------------------
# Conversão para visualização (MarkerArray) — usado pelo visualization_node
# ---------------------------------------------------------------------------


def _make_clear_marker(stamp, frame_id: str) -> Marker:
    """Limpa marcadores anteriores para evitar caixas ou linhas fantasma."""
    clear = Marker()
    clear.header.stamp = stamp
    clear.header.frame_id = frame_id
    clear.action = Marker.DELETEALL
    return clear


def _build_box_markers(boxes, stamp, frame_id: str) -> list[Marker]:
    markers: list[Marker] = []
    for raw_box in boxes:
        box = _box_to_dict(raw_box)
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = "obstacles"
        m.id = int(box["id"])
        m.type = Marker.CUBE
        m.action = Marker.ADD

        cx, cy, cz = box["center"]
        m.pose.position.x = float(cx)
        m.pose.position.y = float(cy)
        m.pose.position.z = float(cz)

        qx, qy, qz, qw = box["quaternion"]
        m.pose.orientation.x = float(qx)
        m.pose.orientation.y = float(qy)
        m.pose.orientation.z = float(qz)
        m.pose.orientation.w = float(qw)

        dx, dy, dz = box["extent"]
        m.scale.x = float(max(dx, 0.1))
        m.scale.y = float(max(dy, 0.1))
        m.scale.z = float(max(dz, 0.1))

        r, g, b, a = _THREAT_COLOR.get(box["threat"], _THREAT_COLOR["low"])
        m.color.r = r
        m.color.g = g
        m.color.b = b
        m.color.a = a
        markers.append(m)
    return markers


def _build_boundary_markers(boundaries, stamp, frame_id: str) -> list[Marker]:
    road = _boundaries_to_dict(boundaries)
    markers: list[Marker] = []

    def add_strip(
        pts, ns: str, marker_id: int, rgb, width: float = 0.08, alpha: float = 0.95
    ):
        if len(pts) < 2:
            return
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = ns
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], alpha
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
        markers.append(m)

    left_est = bool(road["left_estimated"])
    right_est = bool(road["right_estimated"])

    if road["state"] == "CRUZAMENTO":
        c_left = (0.65, 0.65, 0.65)
        c_right = (0.65, 0.65, 0.65)
        c_center = (0.50, 0.70, 0.85)
        alpha = 0.60
    else:
        c_left = (1.0, 0.45, 0.0) if left_est else (1.0, 0.85, 0.0)
        c_right = (1.0, 0.45, 0.0) if right_est else (1.0, 0.85, 0.0)
        c_center = (0.2, 0.9, 0.7) if (left_est or right_est) else (0.1, 1.0, 0.3)
        alpha = 0.95

    add_strip(road["left_points"], "road_left", 0, c_left, width=0.10, alpha=alpha)
    add_strip(road["right_points"], "road_right", 1, c_right, width=0.10, alpha=alpha)
    add_strip(road["center_points"], "road_center", 2, c_center, width=0.07, alpha=alpha)

    raw_pts = list(road["raw_left_points"]) + list(road["raw_right_points"])
    if raw_pts:
        pm = Marker()
        pm.header.stamp = stamp
        pm.header.frame_id = frame_id
        pm.ns = "road_raw_edges"
        pm.id = 3
        pm.type = Marker.POINTS
        pm.action = Marker.ADD
        pm.pose.orientation.w = 1.0
        pm.scale.x = 0.14
        pm.scale.y = 0.14
        pm.color.r, pm.color.g, pm.color.b, pm.color.a = 1.0, 1.0, 1.0, 0.9
        pm.points = [
            Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in raw_pts
        ]
        markers.append(pm)

    return markers


def _build_parking_markers(spots, stamp, frame_id: str) -> list[Marker]:
    markers: list[Marker] = []
    for raw_spot in spots:
        spot = _spot_to_dict(raw_spot)
        pts = [Point(x=float(c[0]), y=float(c[1]), z=float(c[2])) for c in spot["corners"]]

        outline = Marker()
        outline.header.stamp = stamp
        outline.header.frame_id = frame_id
        outline.ns = "parking_outline"
        outline.id = int(spot["id"])
        outline.type = Marker.LINE_STRIP
        outline.action = Marker.ADD
        outline.pose.orientation.w = 1.0
        outline.scale.x = 0.08
        outline.color.r, outline.color.g, outline.color.b, outline.color.a = (
            0.0,
            1.0,
            0.55,
            0.95,
        )
        outline.points = [pts[0], pts[1], pts[2], pts[3], pts[0]]
        markers.append(outline)

        fill = Marker()
        fill.header.stamp = stamp
        fill.header.frame_id = frame_id
        fill.ns = "parking_fill"
        fill.id = int(spot["id"])
        fill.type = Marker.TRIANGLE_LIST
        fill.action = Marker.ADD
        fill.pose.orientation.w = 1.0
        fill.scale.x = fill.scale.y = fill.scale.z = 1.0
        fill.color.r, fill.color.g, fill.color.b, fill.color.a = 0.0, 0.95, 0.50, 0.25
        fill.points = [pts[0], pts[1], pts[2], pts[0], pts[2], pts[3]]
        markers.append(fill)

        cx, cy, cz = spot["center"]
        label = Marker()
        label.header.stamp = stamp
        label.header.frame_id = frame_id
        label.ns = "parking_label"
        label.id = int(spot["id"])
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(cx)
        label.pose.position.y = float(cy)
        label.pose.position.z = float(cz + 0.65)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.r, label.color.g, label.color.b, label.color.a = 0.9, 1.0, 0.95, 1.0
        label.text = f"ESTAC. ({spot['side']}) {spot['length_m']:.1f}m"
        markers.append(label)

    return markers


def boxes_to_marker_array(boxes, stamp, frame_id: str) -> MarkerArray:
    """Publica apenas as caixas 3D orientadas dos obstáculos."""
    arr = MarkerArray()
    arr.markers.append(_make_clear_marker(stamp, frame_id))
    arr.markers.extend(_build_box_markers(boxes, stamp, frame_id))
    return arr


def boundaries_to_marker_array(boundaries, stamp, frame_id: str) -> MarkerArray:
    """Publica apenas os limites da estrada e linha central."""
    arr = MarkerArray()
    arr.markers.append(_make_clear_marker(stamp, frame_id))
    arr.markers.extend(_build_boundary_markers(boundaries, stamp, frame_id))
    return arr


def scene_to_marker_array(boxes, boundaries, stamp, frame_id: str) -> MarkerArray:
    """Publica obstáculos reclassificados e limites da estrada numa única vista."""
    arr = MarkerArray()
    arr.markers.append(_make_clear_marker(stamp, frame_id))
    arr.markers.extend(_build_boundary_markers(boundaries, stamp, frame_id))
    arr.markers.extend(_build_box_markers(boxes, stamp, frame_id))
    return arr


def parking_to_marker_array(spots, stamp, frame_id: str) -> MarkerArray:
    """Publica lugares candidatos de estacionamento (quando enable_parking=true)."""
    arr = MarkerArray()
    arr.markers.append(_make_clear_marker(stamp, frame_id))
    arr.markers.extend(_build_parking_markers(spots, stamp, frame_id))
    return arr


def json_to_marker_arrays(
    payload: str,
) -> tuple[MarkerArray, MarkerArray, MarkerArray, MarkerArray | None]:
    """Converte o JSON publicado em percecao_dados nos MarkerArrays de visualização."""
    data = json.loads(payload)
    stamp = Time(
        sec=int(data["stamp"]["sec"]),
        nanosec=int(data["stamp"]["nanosec"]),
    )
    frame_id = str(data["frame_id"])
    boxes = data.get("obstacles", [])
    road = data["road"]

    boxes_arr = boxes_to_marker_array(boxes, stamp, frame_id)
    boundaries_arr = boundaries_to_marker_array(road, stamp, frame_id)
    scene_arr = scene_to_marker_array(boxes, road, stamp, frame_id)

    parking_arr = None
    if data.get("enable_parking", False):
        parking_arr = parking_to_marker_array(
            data.get("parking_spots", []), stamp, frame_id
        )

    return boxes_arr, boundaries_arr, scene_arr, parking_arr
