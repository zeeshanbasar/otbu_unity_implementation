import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from TerrainMap.unityTerrainController import UnityTerrainController


class UnityTerrainControllerTests(unittest.TestCase):
    def test_highest_point_is_mapped_from_unity_to_python_coordinates(self):
        controller = UnityTerrainController()

        def fake_send(command):
            return {
                "status": "success",
                "request_id": command["request_id"],
                "x": 10.0,
                "y": 30.0,
                "z": 20.0,
            }

        controller.send_command = fake_send
        np.testing.assert_allclose(
            controller.get_highest_point(),
            [10.0, 20.0, 30.0],
        )


if __name__ == "__main__":
    unittest.main()
