"""Conservatively collapse vertical lidar layers into horizontal obstacle ranges."""
import numpy as np


def horizontal_ranges(scan):
    layers = max(1, scan.vertical_count)
    count = scan.count or len(scan.ranges)
    values = np.asarray(scan.ranges, dtype=float)
    if count == 0 or len(values) != count*layers:
        return np.zeros(count)
    values = values.reshape(layers, count)
    angles = scan.vertical_angle_min + np.arange(layers)*scan.vertical_angle_step
    # Invalid returns fail closed. Positive infinity denotes clear space.
    values = np.where(np.isposinf(values), scan.range_max, values)
    values = np.where(np.isfinite(values) & (values > 0), values, 0)
    return (values*np.cos(angles[:, None])).min(axis=0)
