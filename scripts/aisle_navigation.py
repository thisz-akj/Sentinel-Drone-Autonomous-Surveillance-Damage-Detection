"""Reactive planar steering from a horizontal lidar mounted on the simulated X500."""
import math
import time

import numpy as np

from inspection_link import read_messages
from predictive_navigation import LidarTracks, predictive_command


class AisleNavigator:
    rotor_radius = 0.66
    safety_padding = 0.45
    radius = rotor_radius + safety_padding
    horizon = 2.6
    reaction_seconds = 0.5
    braking_acceleration = 0.7

    def __init__(self, listener):
        self.listener = listener
        self.scan = None
        self.tracker = LidarTracks()
        self.side = 0
        self.mode = None
        self.preferred_side = 1
        self.last_detour_side = 0

    def start_leg(self, preferred_side=1):
        self.side = 0
        self.preferred_side = preferred_side
        self.last_detour_side = 0

    def steer(self, velocity, yaw, distance, measured_velocity=None, position=None, sim_time=None, attitudes=None):
        for scan in read_messages(self.listener):
            self.scan = scan
        scan = self.scan
        if scan is None or time.monotonic() - scan["received"] > 0.65:
            return np.zeros(2), "scan_hold"
        ranges = np.asarray(scan["ranges"])
        if not len(ranges) or np.any(~np.isfinite(ranges)) or np.any(ranges <= 0):
            return np.zeros(2), "scan_hold"
        if attitudes:
            attitude = min(attitudes, key=lambda a: abs(a.time_boot_ms*.001-scan["stamp"]))
            if abs(attitude.time_boot_ms*.001-scan["stamp"]) > .2:
                return np.zeros(2), "scan_hold"
            yaw = attitude.yaw
        angles = yaw - (scan["start"] + np.arange(len(ranges)) * scan["step"])
        points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))
        speed = np.linalg.norm(velocity)
        actual = np.asarray(measured_velocity if measured_velocity is not None else velocity)
        actual_speed = float(np.linalg.norm(actual))

        if position is not None and sim_time is not None:
            stamp = scan["stamp"]
            age = sim_time-stamp
            if not -.15 <= age <= .4:
                return np.zeros(2), "scan_hold"
            origin = np.asarray(position)
            valid = ranges < 7.4  # No-return rays at the projected 8 m sensor limit.
            self.tracker.observe(points+origin-actual*max(0.,age), valid, stamp)
            moving = self.tracker.moving_returns(origin, max(stamp,sim_time))
            if moving is not None:
                static = [t.points-origin for t in self.tracker.tracks
                          if t.hits < 3 or np.linalg.norm(t.velocity) <= .15]
                return predictive_command(velocity, actual, moving,
                                          np.concatenate(static) if static else [],
                                          self.radius, self.braking_acceleration,
                                          self.reaction_seconds+max(0.,age))

        def clear(direction, length):
            along = points @ direction
            closest = np.clip(along, 0, length)
            gap = np.linalg.norm(points - closest[:, None] * direction, axis=1)
            # Permit retreat from an encroached buffer only when every nearby
            # return gets farther away along the entire proposed segment.
            inside = np.linalg.norm(points, axis=1) < self.radius
            return not np.any((inside & (along > 0)) | (~inside & (gap < self.radius)))

        stopping_distance = (actual_speed * self.reaction_seconds
                             + actual_speed**2 / (2*self.braking_acceleration))
        if actual_speed > 0.08 and not clear(actual / actual_speed, stopping_distance):
            return np.zeros(2), "brake_hold"
        if speed < 0.001:
            return np.zeros(2), "tracking"
        desired = velocity / speed

        if clear(desired, min(self.horizon, distance)):
            self.side = 0
            return velocity, "tracking"
        if actual_speed > 0.12 and not self.side:
            return np.zeros(2), "brake_hold"
        preferred = self.side or self.preferred_side
        for sign in (preferred, -preferred):
            for offset in (25, 45, 65, 85, 100, 130, 160, 180):
                a = math.radians(offset * sign)
                direction = np.array([desired[0]*math.cos(a) - desired[1]*math.sin(a),
                                      desired[0]*math.sin(a) + desired[1]*math.cos(a)])
                if clear(direction, 1.05):
                    self.side = sign
                    self.last_detour_side = sign
                    return direction * min(speed, 0.43), "detour"
        return np.zeros(2), "obstacle_hold"
