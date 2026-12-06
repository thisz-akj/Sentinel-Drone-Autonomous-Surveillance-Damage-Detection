"""Projection and ray intersection for the mapped inspection panels."""

import cv2
import numpy as np


OPTICAL_TO_LINK = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
OPTICAL_TO_BODY = np.diag([1, -1, -1]) @ OPTICAL_TO_LINK
CAMERA_IN_BODY_M = np.array([0.56, 0, -0.03])


def surface_plane(panel, scene):
    angle = panel.get("yaw_rad", 0.0)
    normal = np.array([np.cos(angle), np.sin(angle), 0.0])
    if "face_center_enu_m" in panel:
        return np.asarray(panel["face_center_enu_m"]), normal
    _, y, z = panel["center_enu_m"]
    return np.array([scene["panel_face_east_m"], y, z]), normal


def project_panel(panel, scene, camera_position, optical_to_world, intrinsics, distortion):
    center, normal = surface_plane(panel, scene)
    tangent = np.array([-normal[1], normal[0], 0.0])
    half_width, half_height = np.asarray(scene["panel_size_m"]) / 2
    corners = np.array([center + y*tangent + [0, 0, z] for y, z in (
        (-half_width, -half_height), (half_width, -half_height),
        (half_width, half_height), (-half_width, half_height),
    )])
    if "cylinder" in panel:
        r = panel["cylinder"]["radius_m"]
        angles = np.array([-1,1,1,-1]) * half_width/r
        corners = (center + np.outer(r*np.sin(angles), tangent)
                   + np.outer(r*(1-np.cos(angles)), normal))
        corners[:,2] += [-half_height,-half_height,half_height,half_height]
    points = (corners - camera_position) @ optical_to_world
    if (points[:, 2] <= 0).any():
        return None
    pixels, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), intrinsics, distortion)
    return np.rint(pixels.reshape(4, 2)).astype(np.int32)


def locate_pixel(pixel, plane, camera_position, optical_to_world, intrinsics, distortion, cylinder=None):
    ray_xy = cv2.undistortPoints(np.asarray([[pixel]], dtype=np.float64),
                                intrinsics, distortion).ravel()
    ray = optical_to_world @ np.array([*ray_xy, 1])
    if cylinder:
        offset = camera_position[:2] - cylinder["axis_xy_m"]
        a = ray[:2] @ ray[:2]
        b = offset @ ray[:2]
        c = offset @ offset - cylinder["radius_m"]**2
        discriminant = b*b - a*c
        if a < 1e-9 or discriminant < 0:
            return None
        for distance in ((-b-np.sqrt(discriminant))/a, (-b+np.sqrt(discriminant))/a):
            point = camera_position + distance*ray
            if distance > 0 and cylinder["z_min_m"] <= point[2] <= cylinder["z_max_m"]:
                return point.tolist()
        return None
    center, normal = plane
    denominator = normal @ ray
    if abs(denominator) < 1e-6:
        return None
    length = normal @ (center - camera_position) / denominator
    return (camera_position + length * ray).tolist() if length > 0 else None
