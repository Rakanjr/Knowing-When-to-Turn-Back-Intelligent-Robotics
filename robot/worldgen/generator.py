"""
World generator: builds an office from a preset and a random seed.

Owner: Abdullah.
DUMMY VERSION: always returns the hand-made test world.
To do: generate rooms, corridors and furniture from config.PRESETS, write a
.wbt file (or spawn objects through a Supervisor), and return the true free
space so coverage can be measured.
DECIDE (Abdullah): where the charger goes in each generated office.
"""

from robot.interfaces import GeneratedWorld, WorldGenerator


class Generator(WorldGenerator):
    def generate(self, preset: str, seed: int) -> GeneratedWorld:
        return GeneratedWorld(
            wbt_path="worlds/test_office.wbt",
            preset=preset,
            seed=seed,
            free_space=None,
        )
