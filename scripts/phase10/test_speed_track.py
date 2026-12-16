"""Check the prepared SITL track and its analytic motion profile without ROS."""

from pathlib import Path
import unittest

from prepared_course import endpoint, load_course, scenario_for, speed_profile


class SpeedTrackTests(unittest.TestCase):
    def test_profile_matches_world_and_target(self):
        scenario = scenario_for("course-speed")
        path = Path(__file__).resolve().parents[2] / "simulation/scenarios" / f"{scenario}.json"
        layout = load_course(path, scenario=scenario)
        grid = layout["test_map"]
        end = endpoint(grid["routes"]["course-speed"], (0, 0, 2.5))
        self.assertEqual(speed_profile(0), (0, 0, 0))
        self.assertEqual(speed_profile(20), (end[0], 0, 0))
        self.assertLess(end[0], layout["floor_size"][0] / 2)
        self.assertLess(end[0], grid["origin"][0] + grid["size"][0] * grid["resolution"])
        for t in (8, 10, 12):
            self.assertAlmostEqual(speed_profile(t)[1] * 3.6, 30)

    def test_ramps_are_continuous_and_bounded(self):
        last_x, last_v, _ = speed_profile(0)
        for i in range(1, 2001):
            x, v, a = speed_profile(i / 100)
            self.assertLessEqual(abs(a), 2)
            self.assertLessEqual(v, 30 / 3.6)
            self.assertGreaterEqual(x, last_x)
            self.assertAlmostEqual((x - last_x) * 100, (v + last_v) / 2, delta=0.0001)
            last_x, last_v = x, v


if __name__ == "__main__":
    unittest.main()
