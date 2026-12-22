import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from robot_fleet import FleetManager, PIDController, astar, warehouse_obstacles


class TestAStar(unittest.TestCase):
    def test_straight_path(self):
        self.assertEqual(astar((0, 0), (2, 0), set(), 5, 5),
                         [(0, 0), (1, 0), (2, 0)])

    def test_path_goes_around_obstacle(self):
        path = astar((0, 1), (2, 1), {(1, 1)}, 3, 3)
        self.assertTrue(path)
        self.assertNotIn((1, 1), path)
        self.assertEqual(path[0], (0, 1))
        self.assertEqual(path[-1], (2, 1))

    def test_blocked_goal_returns_empty(self):
        wall = {(1, y) for y in range(3)}
        self.assertEqual(astar((0, 1), (2, 1), wall, 3, 3), [])


class TestPID(unittest.TestCase):
    def test_output_shrinks_as_error_shrinks(self):
        pid = PIDController()
        big = pid.update(10.0)
        pid.reset()
        small = pid.update(1.0)
        self.assertGreater(big, small)


class TestFleet(unittest.TestCase):
    def test_fleet_completes_all_tasks(self):
        fleet = FleetManager(obstacles=warehouse_obstacles())
        for pos in [(1, 1), (1, 14), (22, 1), (22, 14)]:
            fleet.add_robot(pos)
        fleet.add_task((3, 3), (21, 12))
        fleet.add_task((8, 12), (2, 2))
        fleet.add_task((14, 4), (20, 14))
        report = fleet.run_until_done()
        self.assertEqual(report["tasks_completed"], 3)
        self.assertGreater(report["total_distance"], 0)

    def test_dynamic_obstacle_triggers_replan_not_crash(self):
        fleet = FleetManager(width=10, height=10)
        fleet.add_robot((0, 5))
        fleet.add_task((2, 5), (9, 5))
        fleet.step()
        fleet.add_obstacle((5, 5))  # crate dropped in the aisle
        report = fleet.run_until_done()
        self.assertEqual(report["tasks_completed"], 1)


if __name__ == "__main__":
    unittest.main()
