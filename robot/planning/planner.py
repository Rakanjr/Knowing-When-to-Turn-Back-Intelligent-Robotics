"""
Cost map, frontier finding and the A* route home.

Owner: Rakan.
DUMMY VERSION: a placeholder so the loop runs from day one.
    - No frontiers yet: path_to_frontier is empty, so the robot wanders.
    - Route home is a straight line to the charger.
To do: cost map with SAFE_DISTANCE_M around walls, frontier detection,
A* to the chosen frontier and to the charger.
"""

from robot import config as cfg
from robot.interfaces import OccupancyMap, PlannerModule, PlanOutput, Pose
##test

class Planner(PlannerModule):
    def update(self, occ_map: OccupancyMap, pose: Pose) -> PlanOutput:
        home = (cfg.CHARGER_X, cfg.CHARGER_Y)
        return PlanOutput(
            path_to_frontier=[],
            path_home=[home],
            route_home_m=pose.distance_to(*home),
            exploration_done=False,
        )
