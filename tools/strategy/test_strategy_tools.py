#!/usr/bin/env python3
"""Unit tests for the strategy tools' pure logic (no ROS, no sim): python3 tools/strategy/test_strategy_tools.py"""
import sys
import types
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def _stub_ros() -> None:
    """keeper_drill.py imports rclpy at module level; stub it when ROS is not sourced."""
    try:
        import rclpy  # noqa: F401
        return
    except ImportError:
        pass
    class _Any:
        def __init__(self, *a, **k):
            pass
    mods = {"rclpy": {"publisher": types.SimpleNamespace(Publisher=_Any)},
            "rclpy.node": {"Node": _Any},
            "rclpy.qos": {"QoSProfile": _Any, "ReliabilityPolicy": types.SimpleNamespace(BEST_EFFORT=0)},
            "geometry_msgs": {}, "geometry_msgs.msg": {"Point": _Any, "Pose2D": _Any, "Vector3": _Any}}
    for name, attrs in mods.items():
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m


_stub_ros()
import ab_match  # noqa: E402
import compare  # noqa: E402
import keeper_drill  # noqa: E402


class LineupTests(unittest.TestCase):
    def test_keeper_and_strikers(self):
        rows = ab_match.parse_lineup(["A=goal_keeper,striker,striker", "B=striker"])
        self.assertEqual(rows, [("robot_01", "A", 1, "goal_keeper"), ("robot_02", "A", 2, "striker"),
                                ("robot_03", "A", 3, "striker"), ("robot_05", "B", 2, "striker")])

    def test_team_b_only(self):
        self.assertEqual(ab_match.parse_lineup(["B=goal_keeper"]), [("robot_04", "B", 1, "goal_keeper")])

    def test_strikers_fill_2_3_then_1(self):
        rows = ab_match.parse_lineup(["A=striker,striker,striker"])
        self.assertEqual([r[2] for r in rows], [2, 3, 1])

    def test_invalid(self):
        for bad in (["C=striker"], ["A=defender"], ["A=goal_keeper,goal_keeper"], ["A=striker", "A=striker"],
                    ["A="], ["A=striker,striker,striker,striker"], []):
            with self.assertRaises(SystemExit, msg=str(bad)):
                ab_match.parse_lineup(bad)

    def test_default_rosters_match_parse(self):
        self.assertEqual(ab_match.parse_lineup(["A=goal_keeper,striker,striker", "B=goal_keeper,striker,striker"]),
                         ab_match.ROSTERS[3])


class TeamIdTests(unittest.TestCase):
    def test_both_teams(self):
        self.assertEqual(ab_match.team_ids(ab_match.ROSTERS[3]), {"A": 29, "B": 39})

    def test_one_team(self):
        self.assertEqual(ab_match.team_ids(ab_match.parse_lineup(["A=goal_keeper"])), {"A": 29, "B": 30})
        self.assertEqual(ab_match.team_ids(ab_match.parse_lineup(["B=striker"])), {"A": 29, "B": 30})


class ShotTests(unittest.TestCase):
    def test_shot_stream_is_deterministic_and_independent(self):
        a = keeper_drill.plan_shot(keeper_drill.shot_rng(1, 5), 1, 3.0)
        keeper_drill.plan_shot(keeper_drill.shot_rng(1, 4), 1, 3.0)  # drawing another shot changes nothing
        b = keeper_drill.plan_shot(keeper_drill.shot_rng(1, 5), 1, 3.0)
        self.assertEqual(a, b)
        self.assertNotEqual(a, keeper_drill.plan_shot(keeper_drill.shot_rng(2, 5), 1, 3.0))

    def test_sides(self):
        left = keeper_drill.plan_shot(keeper_drill.shot_rng(1, 1), 1, 4.0)
        right = keeper_drill.plan_shot(keeper_drill.shot_rng(1, 2), -1, 4.0)
        self.assertEqual((left["side"], right["side"]), ("left", "right"))
        self.assertGreater(left["y"], 0)
        self.assertLess(right["y"], 0)
        self.assertLess(left["target_y"], 0)  # aimed at the far half of the goal
        self.assertGreater(right["target_y"], 0)
        self.assertEqual(left["speed"], 4.0)

    def test_side_alternation(self):
        first = 1
        sides = [first * (-1) ** (n - 1) for n in range(1, 6)]
        self.assertEqual(sides, [1, -1, 1, -1, 1])

    def test_speed_picker_fixed(self):
        pick = keeper_drill.speed_picker("5", 1)
        self.assertEqual([pick(n) for n in (1, 2, 9)], [5.0, 5.0, 5.0])

    def test_speed_picker_list_each_from_both_sides(self):
        pick = keeper_drill.speed_picker("2,3,4,5", 1)
        self.assertEqual([pick(n) for n in range(1, 11)], [2, 2, 3, 3, 4, 4, 5, 5, 2, 2])

    def test_speed_picker_range(self):
        pick = keeper_drill.speed_picker("3-6", 1)
        vals = [pick(n) for n in range(1, 30)]
        self.assertTrue(all(3.0 <= v <= 6.0 for v in vals))
        self.assertEqual(vals, [keeper_drill.speed_picker("3-6", 1)(n) for n in range(1, 30)])
        self.assertGreater(len(set(vals)), 5)


class McNemarTests(unittest.TestCase):
    def test_values(self):
        self.assertEqual(compare.mcnemar_p(9, 8), 1.0)
        self.assertAlmostEqual(compare.mcnemar_p(10, 0), 0.00195, places=4)
        self.assertAlmostEqual(compare.mcnemar_p(0, 10), 0.00195, places=4)
        self.assertEqual(compare.mcnemar_p(0, 0), 1.0)


def _load_robocup_sim():
    """The launcher script (no .py suffix) as a module."""
    import importlib.machinery
    import importlib.util
    loader = importlib.machinery.SourceFileLoader("robocup_sim_cli", str(HERE.parents[1] / "robocup_sim"))
    mod = importlib.util.module_from_spec(importlib.util.spec_from_loader(loader.name, loader))
    loader.exec_module(mod)
    return mod


class GcReceiverTests(unittest.TestCase):
    """`robocup_sim up` must publish /soccer/game_controller with the brains' own messages when their workspace has
    its receiver: this repo's HL v12 messages are laid out differently, and the brains then drop every packet."""

    def setUp(self):
        try:
            self.rs = _load_robocup_sim()
        except ImportError as e:  # PyYAML missing on a bare host
            self.skipTest(f"robocup_sim not importable: {e}")

    def test_brain_receiver_when_the_workspace_has_one(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            ws = Path(d)
            node = ws / self.rs.BRAIN_GC_NODE
            node.parent.mkdir(parents=True)
            node.write_text("")
            setups, cmd, overlay = self.rs.gc_receiver(ws, "/repo/install/setup.bash")
            self.assertEqual(overlay, ws)
            self.assertIn("ros2 run brain game_controller_node", cmd)
            self.assertIn("port:=3838", cmd)  # where the referee panel sends
            self.assertEqual(setups[-1], str(ws / "install/setup.bash"))
            self.assertNotIn("/repo/install/setup.bash", setups)  # the brain's messages, not this repo's
            self.assertEqual(self.rs.BRAIN_GC_NODE, ab_match.GC_NODE)  # the receiver ab_match runs

    def test_built_in_receiver_otherwise(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            setups, cmd, overlay = self.rs.gc_receiver(Path(d), "/repo/install/setup.bash")
            self.assertIsNone(overlay)
            self.assertEqual(cmd, "ros2 launch game_controller launch.py")
            self.assertEqual(setups[-1], "/repo/install/setup.bash")


if __name__ == "__main__":
    unittest.main()
