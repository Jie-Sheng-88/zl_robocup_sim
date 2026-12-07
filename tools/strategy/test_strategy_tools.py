#!/usr/bin/env python3
"""Unit tests for the strategy tools' pure logic (no ROS, no sim): python3 tools/strategy/test_strategy_tools.py"""
import math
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


class OrbitGeometryTests(unittest.TestCase):
    def setUp(self):
        import orbit_scenario
        self.o = orbit_scenario

    def test_frames(self):
        o = self.o
        x, y, th = o.own_to_world(True, 1.0, -2.0, 0.5)
        self.assertAlmostEqual(x, -1.0)
        self.assertAlmostEqual(y, 2.0)
        self.assertAlmostEqual(th, o.wrap(0.5 + math.pi))
        self.assertEqual(o.own_to_world(False, 1.0, -2.0, 0.5), (1.0, -2.0, 0.5))
        self.assertTrue(o.is_team_a("robot_03"))
        self.assertFalse(o.is_team_a("robot_04"))

    def test_goal_side_right(self):
        o = self.o
        sc = o.SCENARIOS["goal-side-right"]
        ball, pose, phi0 = o.start_pose(sc)
        target = o.behind_angle(ball)
        self.assertAlmostEqual(o.kick_dir(ball), 0.32175, places=4)
        self.assertEqual(o.shorter_dir(phi0, target), -1)   # the old rule goes CW, the expectation is CCW
        self.assertEqual(sc["expect"], 1)
        self.assertAlmostEqual(math.hypot(pose[0] - 1.0, pose[1] + 2.0), 0.92)
        self.assertAlmostEqual(o.wrap(pose[2] - phi0 - math.pi), 0.0)  # facing the ball

    def test_mirror_and_behind(self):
        o = self.o
        ball, _, phi0 = o.start_pose(o.SCENARIOS["goal-side-left"])
        self.assertEqual(o.shorter_dir(phi0, o.behind_angle(ball)), 1)
        ball, _, phi0 = o.start_pose(o.SCENARIOS["behind-ball"])
        self.assertAlmostEqual(abs(o.wrap(phi0 - o.behind_angle(ball))), 0.7)
        self.assertEqual(o.shorter_dir(phi0, o.behind_angle(ball)), -1)

    def test_crossed_guard(self):
        o = self.o
        g = o.guard_angle((1.0, -2.0))
        ccw = [o.wrap(0.2 + 0.1 * i) for i in range(33)]   # 0.2 .. 3.4 passes the guard at 2.9
        cw = [o.wrap(0.2 - 0.1 * i) for i in range(31)]    # 0.2 .. -2.8 does not
        self.assertTrue(o.crossed_guard(ccw, g))
        self.assertFalse(o.crossed_guard(cw, g))

    def test_analyse_and_wobble(self):
        o = self.o
        sc = o.SCENARIOS["goal-side-right"]
        _, _, phi0 = o.start_pose(sc)
        rows = []
        for i in range(40):  # CCW round to the spot behind the ball
            phi = phi0 + 0.09 * i
            rows.append(dict(t=i / 10, robot=[1 + 0.9 * math.cos(phi), -2 + 0.9 * math.sin(phi), 0.0],
                             ball=[1.0, -2.0], dec="adjust"))
        r = o.analyse(sc, rows, [1, 1, -1])
        self.assertEqual(r["observed"], 1)
        self.assertTrue(r["goal_side"])
        self.assertTrue(r["passed"])
        self.assertEqual(r["orbit_signs"], {"1": 2, "-1": 1})
        self.assertFalse(r["ball_shoved"])
        self.assertEqual(o.wobble([0.0, 0.05, 0.1, 0.05, 0.0, 0.05, 0.1, 0.05, 0.0], 3.0, None)[0], 3)
        self.assertEqual(o.wobble([0.0] * 6, 3.0, None)[0], 0)

    def _rows(self, name, phis, dec="adjust"):
        o = self.o
        ball = o.SCENARIOS[name]["ball"]
        return [dict(t=i / 10, robot=[ball[0] + 0.8 * math.cos(p), ball[1] + 0.8 * math.sin(p), 0.0],
                     ball=list(ball), dec=dec) for i, p in enumerate(phis)]

    def test_stationary_is_never_pass(self):
        o = self.o
        for name, sc in o.SCENARIOS.items():
            _, _, phi0 = o.start_pose(sc)
            for end in ("timeout", "decision:kick"):
                r = o.analyse(sc, self._rows(name, [phi0] * 50), [], end)
                self.assertNotEqual(r["result"], "PASS", (name, end))

    def test_never_arriving_goal_side_fails(self):
        o = self.o
        sc = o.SCENARIOS["goal-side-right"]
        _, _, phi0 = o.start_pose(sc)
        rows = self._rows("goal-side-right", [phi0 + 0.02 * i for i in range(60)])   # CCW but stops half way
        r = o.analyse(sc, rows, [], "timeout")
        self.assertEqual(r["observed"], 1)
        self.assertIsNone(r["t_behind"])
        self.assertEqual(r["result"], "FAIL")
        r = o.analyse(sc, rows, [], "decision:auto_visual_kick")
        self.assertEqual((r["result"], r["end"]), ("FAIL", "decision:auto_visual_kick"))

    def test_goal_side_left(self):
        o = self.o
        sc = o.SCENARIOS["goal-side-left"]
        _, _, phi0 = o.start_pose(sc)
        cw = self._rows("goal-side-left", [phi0 - 0.09 * i for i in range(40)])
        r = o.analyse(sc, cw, [], "behind")
        self.assertEqual((r["observed"], r["goal_side"], r["result"]), (-1, True, "PASS"))
        ccw = self._rows("goal-side-left", [phi0 + 0.05 * i for i in range(40)])   # the short way round: wrong
        self.assertEqual(o.analyse(sc, ccw, [], "behind")["result"], "FAIL")

    def test_behind_ball_kick_before_moving_is_inconclusive(self):
        o = self.o
        sc = o.SCENARIOS["behind-ball"]
        _, _, phi0 = o.start_pose(sc)
        r = o.analyse(sc, self._rows("behind-ball", [phi0] * 5, "auto_visual_kick"), [], "decision:auto_visual_kick")
        self.assertEqual(r["result"], "INCONCLUSIVE")
        self.assertIn("before Adjust moved", r["note"])
        short = o.shorter_dir(phi0, o.behind_angle(sc["ball"]))
        moved = self._rows("behind-ball", [phi0 + short * 0.03 * i for i in range(8)])
        self.assertEqual(o.analyse(sc, moved, [], "decision:kick")["result"], "PASS")

    def test_team_a_start_converts_to_world(self):
        o = self.o
        sc = o.SCENARIOS["goal-side-right"]
        ball, pose, phi0 = o.start_pose(sc)
        bw = o.world_to_own(True, ball[0], ball[1], 0.0)
        rw = o.own_to_world(True, *pose)
        self.assertAlmostEqual(bw[0], -1.0)
        self.assertAlmostEqual(bw[1], 2.0)
        self.assertAlmostEqual(rw[0], -pose[0])
        self.assertAlmostEqual(rw[1], -pose[1])
        # facing the ball in the world too
        self.assertAlmostEqual(o.wrap(rw[2] - math.atan2(bw[1] - rw[1], bw[0] - rw[0])), 0.0)


class SideBySideTests(unittest.TestCase):
    def setUp(self):
        import side_by_side
        self.s = side_by_side

    def _c(self, sc, n, order, result="PASS", observed=1):
        return dict(scenario=sc, n=n, order=order, result=result, observed=observed, path=f"{sc}_{n}.mp4")

    def test_pairs_follow_the_recorded_order(self):
        left = {(sc, n): self._c(sc, n, o) for o, (sc, n) in enumerate(
            [("b", 1), ("b", 2), ("a", 1), ("a", 2)])}
        right = {k: dict(v, result="FAIL") for k, v in left.items()}
        pairs, missing = self.s.pair_clips(left, right)
        self.assertEqual([k for k, _, _ in pairs], [("b", 1), ("b", 2), ("a", 1), ("a", 2)])
        self.assertEqual(missing, [])
        self.assertEqual(pairs[0][2]["result"], "FAIL")

    def test_unpaired_clips_are_reported_not_paired(self):
        left = {("a", 1): self._c("a", 1, 0), ("a", 2): self._c("a", 2, 1)}
        right = {("a", 1): self._c("a", 1, 0), ("c", 1): self._c("c", 1, 1)}
        pairs, missing = self.s.pair_clips(left, right)
        self.assertEqual([k for k, _, _ in pairs], [("a", 1)])
        self.assertEqual(missing, [("a", 2), ("c", 1)])

    def test_labels(self):
        self.assertEqual(self.s.label_text("main", dict(result="FAIL", observed=-1)), "main - FAIL (CW)")
        self.assertEqual(self.s.label_text("PR", dict(result="PASS", observed_dir="CCW")), "PR - PASS (CCW)")
        self.assertEqual(self.s.title_text(("goal-side-left", 2)), "goal-side-left - run 2")

    def test_padding_ends_both_together(self):
        pl, pr = self.s.pad_seconds(5.0, 8.5)
        self.assertEqual((pl, pr), (3.5, 0.0))
        self.assertEqual(self.s.pad_seconds(4.0, 4.0), (0.0, 0.0))

    def test_load_clips_needs_the_mp4(self):
        import json
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "x__a__1.json").write_text(json.dumps(dict(scenario="a", n=1, result="PASS")))
            (d / "x__a__2.json").write_text(json.dumps(dict(scenario="a", n=2, result="PASS")))
            (d / "x__a__1.mp4").write_bytes(b"")
            (d / "junk.json").write_text("{")
            self.assertEqual(list(self.s.load_clips(d)), [("a", 1)])


if __name__ == "__main__":
    unittest.main()
