"""The swarm's DimOS modules.

    SwarmFleetModule       owns the drones; publishes swarm_state and gps_location
    FormationModule        formation shapes, turning
    FollowLeaderModule     follow the leader
    AltitudeLayersModule   a different height for every drone
    OrbitModule            circling a point or a GPS coordinate
    GpsNavigationModule    GPS report, fly to a coordinate
    PlacesModule           map knowledge: fly to, or circle, an address or a named place
    SimulatorModule        starts and stops the simulator (Gazebo or SIH) with DimOS

Only SwarmFleetModule talks to the drones. The rest receive its `swarm_state`
stream and call it through `SwarmFleetSpec`.
"""
from .altitude_module import AltitudeLayersModule
from .fleet_module import SwarmFleetModule
from .follow_leader_module import FollowLeaderModule
from .formation_module import FormationModule
from .gps_module import GpsNavigationModule
from .orbit_module import OrbitModule
from .places_module import PlacesModule
from .simulator_module import SimulatorModule

__all__ = [
    "AltitudeLayersModule",
    "FollowLeaderModule",
    "FormationModule",
    "GpsNavigationModule",
    "OrbitModule",
    "PlacesModule",
    "SimulatorModule",
    "SwarmFleetModule",
]
