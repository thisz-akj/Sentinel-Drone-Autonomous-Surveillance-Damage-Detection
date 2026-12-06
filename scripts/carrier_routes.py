"""Prescribed traffic trajectories in the process bay's ENU frame."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CarrierRoute:
    name: str
    center_north: float
    amplitude: float
    angular_speed: float
    phase: float
    center_east: float = 0.0
    yaw: float = 0.0

    def xy(self, sim_seconds):
        distance = self.amplitude * math.sin(self.angular_speed * sim_seconds + self.phase)
        return (self.center_east + distance * math.cos(self.yaw),
                self.center_north + distance * math.sin(self.yaw))


# A common period preserves the clearance at both crossings on every cycle.
# The longitudinal forklifts travel in opposite directions.
CARRIERS = (
    CarrierRoute("crossing_carrier", -1.8, 10.5, 0.085, math.pi, -2.0),
    CarrierRoute("north_carrier", 1.85, 10.5, 0.085, 0.0, -2.0),
    CarrierRoute("transfer_forklift", 0.0, 1.0, 0.085, 0.0, -9.4, math.pi/2),
)
