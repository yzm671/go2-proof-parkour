"""Parkour-Aware & Gate-Aware 3D Autonomous Navigation stack for Unitree Go2 EDU.

Strictly Python 3.8 + pure NumPy compatible (zero ROS2/C++ dependencies inside
the core perception/planning algorithms) so the exact same code runs inside
MuJoCo Sim2Sim verification and onboard the Go2 EDU Jetson Orin NX.
"""

from __future__ import annotations

from deploy.nav.elevation_map import ElevationGrid, RollingElevationMap
from deploy.nav.global_astar import GlobalAStarPlanner
from deploy.nav.mppi_planner import MPPIOutput, ParkourMPPIPlanner
from deploy.nav.traversability import (
    PARKOUR_PROFILES,
    ParkourProfile,
    ParkourTraversabilityAnalyzer,
    TraversabilityMap,
)

__all__ = [
    "ElevationGrid",
    "RollingElevationMap",
    "ParkourProfile",
    "PARKOUR_PROFILES",
    "TraversabilityMap",
    "ParkourTraversabilityAnalyzer",
    "GlobalAStarPlanner",
    "MPPIOutput",
    "ParkourMPPIPlanner",
]
