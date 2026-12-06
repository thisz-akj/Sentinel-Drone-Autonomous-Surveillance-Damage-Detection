"""Track lidar clusters in local NED and evaluate reachable planar motions."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Track:
    center: np.ndarray
    velocity: np.ndarray
    points: np.ndarray
    stamp: float
    hits: int


class LidarTracks:
    def __init__(self):
        self.tracks = []
        self.stamp = None

    def observe(self, points, valid, stamp):
        if self.stamp is not None and stamp <= self.stamp:
            return
        self.stamp = stamp
        indices = np.flatnonzero(valid)
        clusters = []
        if indices.size:
            breaks = (np.diff(indices) > 1) | (np.linalg.norm(np.diff(points[indices], axis=0), axis=1) > .45)
            clusters = list(np.split(indices, np.flatnonzero(breaks) + 1))
            if len(clusters) > 1 and indices[0] == 0 and indices[-1] == len(valid)-1 and np.linalg.norm(points[0]-points[-1]) < .45:
                clusters[0] = np.concatenate((clusters.pop(), clusters[0]))
        old = [t for t in self.tracks if stamp-t.stamp < .65]
        centers = [points[c].mean(axis=0) for c in clusters]
        pairs = []
        for i, track in enumerate(old):
            dt = stamp-track.stamp
            predicted = track.center + track.velocity*dt
            for j, center in enumerate(centers):
                gap = np.linalg.norm(center-predicted)
                if gap < .35 + 1.5*dt:
                    pairs.append((gap, i, j))
        matches = {}
        used = set()
        for _, i, j in sorted(pairs):
            if i not in used and j not in matches:
                matches[j] = old[i]
                used.add(i)
        tracks = [t for i,t in enumerate(old) if i not in used]
        for j, cluster in enumerate(clusters):
            center = centers[j]
            velocity = np.zeros(2)
            hits = 1
            if j in matches:
                previous = matches[j]
                dt = stamp-previous.stamp
                observed = (center-previous.center)/dt
                observed *= min(1., 1.5/max(np.linalg.norm(observed), .001))
                weight = dt/(.35+dt)
                velocity = previous.velocity*(1-weight) + observed*weight
                hits += previous.hits
            tracks.append(Track(center, velocity, points[cluster], stamp, hits))
        self.tracks = tracks

    def moving_returns(self, origin, stamp):
        moving = [t for t in self.tracks if t.hits >= 3 and np.linalg.norm(t.velocity) > .15 and 0 <= stamp-t.stamp < .65]
        if not moving:
            return None
        positions = np.concatenate([t.points-origin+t.velocity*(stamp-t.stamp) for t in moving])
        velocities = np.concatenate([np.broadcast_to(t.velocity,t.points.shape) for t in moving])
        return positions, velocities


def predictive_command(desired, actual, moving, static_points, radius, acceleration, delay):
    """Sample attainable velocities and check simultaneous positions for three seconds."""
    angle = np.arctan2(desired[1], desired[0])
    headings = angle + np.arange(16)*np.pi/8
    directions = np.column_stack((np.cos(headings), np.sin(headings)))
    commands = np.vstack((desired, [0., 0.], directions*.35, directions*.65))
    position = np.zeros_like(commands)
    velocity = np.tile(actual, (len(commands), 1))
    clearances = np.full(len(commands), np.inf)
    points, motion = moving
    dt = .2
    for step in range(1, 16):
        t = step*dt
        previous = velocity.copy()
        if t > delay:
            delta = commands-velocity
            velocity += delta*np.minimum(1., acceleration*dt/np.maximum(np.linalg.norm(delta,axis=1), .001))[:,None]
        position += .5*(previous+velocity)*dt
        # Inflate the envelope for between-sample motion and prediction uncertainty.
        future = points+motion*t
        gap = np.linalg.norm(position[:,None]-future, axis=2).min(axis=1) - .14 - .10*t
        if len(static_points):
            gap = np.minimum(gap,np.linalg.norm(position[:,None]-static_points,axis=2).min(axis=1)-.08)
        clearances = np.minimum(clearances,gap)
    feasible = clearances >= radius
    if feasible.any():
        cost = np.linalg.norm(commands-desired,axis=1)
        choice = np.argmin(np.where(feasible,cost,np.inf))
        mode = 'tracking' if choice == 0 else ('traffic_wait' if choice == 1 else 'predictive_detour')
    else:
        choice = np.argmax(clearances)
        mode = 'clearance_recovery'
    return commands[choice], mode
