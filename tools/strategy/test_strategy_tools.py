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
        import scenario
        self.o = scenario
        self.S = scenario.load_scenarios(HERE / "scenarios" / "goal_side_orbit.yaml")["scenarios"]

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
        sc = self.S["goal-side-right"]
        ball, pose, phi0 = o.start_pose(sc)
        target = o.behind_angle(ball)
        self.assertAlmostEqual(o.kick_dir(ball), 0.32175, places=4)
        self.assertEqual(o.shorter_dir(phi0, target), -1)   # the old rule goes CW, the expectation is CCW
        self.assertEqual(sc["check"]["expect"], 1)
        self.assertAlmostEqual(math.hypot(pose[0] - 1.0, pose[1] + 2.0), 0.92)
        self.assertAlmostEqual(o.wrap(pose[2] - phi0 - math.pi), 0.0)  # facing the ball

    def test_mirror_and_behind(self):
        o = self.o
        ball, _, phi0 = o.start_pose(self.S["goal-side-left"])
        self.assertEqual(o.shorter_dir(phi0, o.behind_angle(ball)), 1)
        ball, _, phi0 = o.start_pose(self.S["behind-ball"])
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
        sc = self.S["goal-side-right"]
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
        ball = self.S[name]["ball"]
        return [dict(t=i / 10, robot=[ball[0] + 0.8 * math.cos(p), ball[1] + 0.8 * math.sin(p), 0.0],
                     ball=list(ball), dec=dec) for i, p in enumerate(phis)]

    def test_stationary_is_never_pass(self):
        o = self.o
        for name, sc in self.S.items():
            _, _, phi0 = o.start_pose(sc)
            for end in ("timeout", "decision:kick"):
                r = o.analyse(sc, self._rows(name, [phi0] * 50), [], end)
                self.assertNotEqual(r["result"], "PASS", (name, end))

    def test_never_arriving_goal_side_fails(self):
        o = self.o
        sc = self.S["goal-side-right"]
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
        sc = self.S["goal-side-left"]
        _, _, phi0 = o.start_pose(sc)
        cw = self._rows("goal-side-left", [phi0 - 0.09 * i for i in range(40)])
        r = o.analyse(sc, cw, [], "behind")
        self.assertEqual((r["observed"], r["goal_side"], r["result"]), (-1, True, "PASS"))
        ccw = self._rows("goal-side-left", [phi0 + 0.05 * i for i in range(40)])   # the short way round: wrong
        self.assertEqual(o.analyse(sc, ccw, [], "behind")["result"], "FAIL")

    def test_behind_ball_kick_before_moving_is_inconclusive(self):
        o = self.o
        sc = self.S["behind-ball"]
        _, _, phi0 = o.start_pose(sc)
        r = o.analyse(sc, self._rows("behind-ball", [phi0] * 5, "auto_visual_kick"), [], "decision:auto_visual_kick")
        self.assertEqual(r["result"], "INCONCLUSIVE")
        self.assertIn("before Adjust moved", r["note"])
        short = o.shorter_dir(phi0, o.behind_angle(sc["ball"]))
        moved = self._rows("behind-ball", [phi0 + short * 0.03 * i for i in range(8)])
        self.assertEqual(o.analyse(sc, moved, [], "decision:kick")["result"], "PASS")

    def test_team_a_start_converts_to_world(self):
        o = self.o
        sc = self.S["goal-side-right"]
        ball, pose, phi0 = o.start_pose(sc)
        bw = o.world_to_own(True, ball[0], ball[1], 0.0)
        rw = o.own_to_world(True, *pose)
        self.assertAlmostEqual(bw[0], -1.0)
        self.assertAlmostEqual(bw[1], 2.0)
        self.assertAlmostEqual(rw[0], -pose[0])
        self.assertAlmostEqual(rw[1], -pose[1])
        # facing the ball in the world too
        self.assertAlmostEqual(o.wrap(rw[2] - math.atan2(bw[1] - rw[1], bw[0] - rw[0])), 0.0)


class ScenarioFileTests(unittest.TestCase):
    def setUp(self):
        import scenario
        self.s = scenario

    def _doc(self, **sc):
        base = dict(ball=[1.0, -2.0], robot={"r": 0.9, "phi": 0.2}, check={"type": "watch"})
        base.update(sc)
        return {"robots_needed": ["robot_05"], "scenarios": {"s": base}}

    def _err(self, doc, text):
        with self.assertRaises(self.s.ScenarioError) as cm:
            self.s.parse_scenarios(doc)
        self.assertIn(text, str(cm.exception))

    def test_shipped_files_load(self):
        for f in ("goal_side_orbit.yaml", "example_decisions.yaml"):
            doc = self.s.load_scenarios(HERE / "scenarios" / f)
            self.assertTrue(doc["description"])
        orbit = self.s.load_scenarios(HERE / "scenarios" / "goal_side_orbit.yaml")["scenarios"]
        self.assertEqual(list(orbit), ["goal-side-right", "goal-side-left", "behind-ball"])
        self.assertEqual([s["check"]["expect"] for s in orbit.values()], [1, -1, "short"])
        self.assertEqual(orbit["goal-side-right"]["pose"], {"r": 0.92, "phi": 0.2})
        self.assertEqual(orbit["behind-ball"]["pose"], {"phi_off": 0.7, "r": 0.6})
        self.assertEqual(orbit["goal-side-left"]["view"], {"distance": 4.5, "elevation": -65.0, "center": "ball"})

    def test_defaults_and_overrides(self):
        doc = self._doc(timeout=7)
        doc["defaults"] = {"robot": "robot_05", "timeout": 20, "view": {"distance": 3, "azimuth_own": 90}}
        sc = self.s.parse_scenarios(doc)["scenarios"]["s"]
        self.assertEqual((sc["robot"], sc["timeout"], sc["kick_off"]), ("robot_05", 7.0, "own"))
        self.assertEqual(sc["view"], {"distance": 3.0, "elevation": -65.0, "azimuth_own": 90.0})

    def test_errors_are_clear(self):
        self._err({"robots_needed": ["robot_05"]}, "missing `scenarios`")
        self._err(self._doc(ball=[1.0]), "scenario 's'.ball: expected [x, y]")
        self._err(self._doc(bal=[1, 2]), "unknown field(s) ['bal']")
        self._err(self._doc(robot={"r": 1.0}), "match no pose form")
        self._err(self._doc(check={"type": "foo"}), "'foo' is not one of")
        self._err(self._doc(check={"type": "orbit"}), "needs `expect`")
        self._err(self._doc(check={"type": "orbit", "expect": 2}), "is not +1, -1 or short")
        self._err(self._doc(check={"type": "decisions"}), "needs must_see and/or must_not_see")
        self._err(self._doc(check={"type": "decisions", "must_see": ["kick"], "end": ["kick"]}),
                  "unknown field(s) ['end']")
        self._err(self._doc(gc={"kick_off": "us"}), "is not own or opponent")
        self._err(self._doc(view={"center": "ball", "lookat": [0, 0]}), "not both")
        self._err(self._doc(others=[{"robot": "robot_02", "x": 1, "y": 1}]), "not in robots_needed")
        self._err(self._doc(others=[{"robot": "robot_05", "x": 1, "y": 1}]), "lists the main robot")
        self._err(self._doc(others=[{"robot": "bob", "x": 1, "y": 1}]), "robot_01 .. robot_06")
        doc = self._doc()
        del doc["scenarios"]["s"]["check"]
        self._err(doc, "missing `check`")

    def test_bad_file_names_the_file(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "x.yaml"
            f.write_text("robots_needed: [robot_05]\nscenarios:\n  a: {ball: [0, 0]}\n")
            with self.assertRaises(self.s.ScenarioError) as cm:
                self.s.load_scenarios(f)
            self.assertIn(str(f), str(cm.exception))
            self.assertIn("missing `robot`", str(cm.exception))
            f.write_text("a: [")
            with self.assertRaises(self.s.ScenarioError):
                self.s.load_scenarios(f)

    def test_pose_forms(self):
        s = self.s
        n = s.parse_scenarios(self._doc(ball=[0.0, 0.0], robot={"x": -1.5, "y": 0.5, "th": 0.1}))["scenarios"]["s"]
        ball, pose, phi = s.start_pose(n)
        self.assertEqual(pose[:2], (-1.5, 0.5))
        self.assertAlmostEqual(pose[2], 0.1)
        self.assertAlmostEqual(phi, math.atan2(0.5, -1.5))
        n = s.parse_scenarios(self._doc(ball=[1.0, -2.0], robot={"phi_off": 0.7, "r": 0.6}))["scenarios"]["s"]
        ball, pose, phi = s.start_pose(n)
        self.assertAlmostEqual(abs(s.wrap(phi - s.behind_angle(ball))), 0.7)
        self.assertAlmostEqual(math.hypot(pose[0] - 1.0, pose[1] + 2.0), 0.6)

    def test_others_use_their_own_team_frame(self):
        s = self.s
        doc = self._doc(others=[{"robot": "robot_02", "x": 2.0, "y": -1.0, "th": 3.0},
                                {"robot": "robot_06", "x": 2.0, "y": -1.0, "th": 3.0}])
        doc["robots_needed"] = ["robot_05", "robot_02", "robot_06"]
        a, b = s.parse_scenarios(doc)["scenarios"]["s"]["others"]
        self.assertEqual(s.other_world_pose(b), (2.0, -1.0, s.wrap(3.0)))       # team B: world = own
        x, y, th = s.other_world_pose(a)                                         # team A: rotated by 180 deg
        self.assertEqual((x, y), (-2.0, 1.0))
        self.assertAlmostEqual(th, s.wrap(3.0 + math.pi))

    def test_view_command(self):
        s = self.s
        sc = s.parse_scenarios(self._doc(view={"center": "ball", "azimuth_own": 90}))["scenarios"]["s"]
        self.assertEqual(s.view_command(sc), "1.000 -2.000 0.1 4.5 90.0 -65.0")
        sc = s.parse_scenarios(self._doc(view={"lookat": [3, 1], "distance": 8}))["scenarios"]["s"]
        sc["robot"] = "robot_02"      # team A: lookat is converted to the world, the camera turns round
        self.assertEqual(s.view_command(sc), "-3.000 -1.000 0.1 8.0 180.0 -65.0")


class DecisionsCheckTests(unittest.TestCase):
    def setUp(self):
        import scenario
        self.s = scenario
        self.sc = scenario.parse_scenarios({
            "robots_needed": ["robot_05"],
            "scenarios": {"k": dict(ball=[0, 0], robot={"x": -1.5, "y": 0, "th": 0}, check=dict(
                type="decisions", must_see=["kick"], must_not_see=["kickoff_walk"], end_on=["kick"], min_time=1))}
        })["scenarios"]["k"]

    def _rows(self, decs, ball_x=0.0):
        return [dict(t=i / 10, robot=[-1.5 + 0.1 * i, 0.0, 0.0], ball=[ball_x, 0.0], dec=d) for i, d in enumerate(decs)]

    def test_pass(self):
        r = self.s.analyse_run(self.sc, self._rows(["walk", "walk", "kick"], 0.4), [], "decision:kick")
        self.assertEqual((r["result"], r["passed"], r["note"]), ("PASS", True, ""))
        self.assertEqual(r["decisions"], {"walk": 2, "kick": 1})
        self.assertAlmostEqual(r["ball_moved"], 0.4)
        self.assertAlmostEqual(r["path_len"], 0.2)

    def test_missing_must_see_fails(self):
        r = self.s.analyse_run(self.sc, self._rows(["walk", "walk"]), [], "timeout")
        self.assertEqual(r["result"], "FAIL")
        self.assertEqual(r["missing"], ["kick"])
        self.assertIn("never saw kick", r["note"])

    def test_forbidden_fails_even_with_must_see(self):
        r = self.s.analyse_run(self.sc, self._rows(["kickoff_walk", "kick"]), [], "decision:kick")
        self.assertEqual((r["result"], r["forbidden"]), ("FAIL", ["kickoff_walk"]))

    def test_seen_counts_from_messages_win_over_samples(self):
        r = self.s.analyse_decisions(self.sc, self._rows(["walk"]), "timeout", {"walk": 30, "kick": 2})
        self.assertEqual(r["result"], "PASS")
        self.assertEqual(r["decisions"], {"walk": 30, "kick": 2})

    def test_watch_has_no_verdict(self):
        sc = dict(self.sc, check={"type": "watch"})
        r = self.s.analyse_run(sc, self._rows(["a", "b"]), [], "timeout")
        self.assertEqual((r["result"], r["passed"]), ("WATCH", True))
        self.assertEqual(r["decisions"], {"a": 1, "b": 1})

    def test_summary_lines(self):
        r = self.s.analyse_run(self.sc, self._rows(["walk", "kick"]), [], "decision:kick")
        self.assertIn("decisions walk:1, kick:1", self.s.short_summary(r))
        self.assertIn("[PASS] k (decisions)", self.s.summary(dict(r, scenario="k")))


class BeforeAfterTests(unittest.TestCase):
    def setUp(self):
        import before_after
        self.b = before_after

    def test_workspace_checks(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            root = Path(d).resolve()
            ws = root / "brain"
            ws.mkdir()
            self.assertIn("install/setup.bash", self.b.ws_problem(ws, root))
            self.assertIn("-DENABLE_RERUN=OFF", self.b.ws_problem(ws, root))
            self.assertIsNone(self.b.ws_problem(ws, root, need_built=False))
            (ws / "install").mkdir()
            (ws / "install" / "setup.bash").write_text("")
            self.assertIsNone(self.b.ws_problem(ws, root))
            self.assertIn("ZL_WORKSPACES", self.b.ws_problem(ws, root / "other"))
            self.assertEqual(self.b.workspaces_root({"ZL_WORKSPACES": d}), root)

    def test_exe_check(self):
        self.assertEqual(self.b.exe_problems(["/w/ws/build/brain/brain_node"], "/w/ws"), [])
        self.assertEqual(self.b.exe_problems(["/w/ws2/build/brain/brain_node"], "/w/ws"), ["/w/ws2/build/brain/brain_node"])
        self.assertTrue(self.b.exe_problems([], "/w/ws"))

    def test_slug_and_container_path(self):
        self.assertEqual(self.b.slug("PR #9 (goal-side orbit)"), "PR-9-goal-side-orbit")
        self.assertEqual(self.b.container_path(self.b.ROOT / "results" / "x", Path("/nowhere")),
                         "/ws/zl_robocup_sim/results/x")
        with self.assertRaises(SystemExit):
            self.b.container_path(Path("/tmp/elsewhere"), Path("/nowhere"))

    def test_summary_table(self):
        doc = dict(description="What changed.", scenarios={"a": dict(name="a", desc="the a case")})
        rb = [dict(scenario="a", n=1, result="FAIL", summary="orbit CW"), dict(scenario="a", n=2, result="PASS", summary="x")]
        ra = [dict(scenario="a", n=1, result="PASS", summary="orbit CCW"),
              dict(scenario="a", n=2, result="FAIL", error="teleport not verified")]
        md = self.b.build_summary(doc, "file", dict(label="main", ws="ws_a", commit="abc1 subject"),
                                  dict(label="PR", ws="ws_b", commit="def2 subject"), rb, ra)
        self.assertIn("What changed.", md)
        self.assertIn("| a | 1 | FAIL | PASS | before: orbit CW<br>after: orbit CCW |", md)
        self.assertIn("| a | 2 | PASS | FAIL (error) |", md)
        self.assertIn("`abc1 subject`", md)
        self.assertIn("main: 1/2 graded runs PASS", md)
        self.assertIn("- `a`: the a case", md)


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
        self.assertEqual(self.s.label_text("PR", dict(result="PASS", check="decisions")), "PR - PASS")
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


def _row(t, ball, robots, score=(0, 0), vel=(0.0, 0.0)):
    """A trace row in team A's frame. robots: [(name, team, x, y, decision)] in the trace frame."""
    return {"t": round(t, 3), "ball": {"x": ball[0], "y": ball[1], "vx": vel[0], "vy": vel[1]},
            "robots": [{"robot": n, "team": tm, "x": x, "y": y, "theta": 0.0, "decision": d, "player_role": "striker"}
                       for n, tm, x, y, d in robots],
            "state": "PLAYING", "score": {"home": score[0], "away": score[1]}, "sim_t": t}


def _orbit_rows(team, direction, ball=(1.0, -2.0), phi0=0.2, steps=40, r=0.9, opp=None, dec="adjust"):
    """The robot of `team` circles the ball (own-frame coordinates) from phi0, sweeping `direction` * 0.1 rad a step.
    An idle opponent sits far away unless opp (own-frame of the OTHER team) is given as a function of the step."""
    import highlights as hl
    name, other = ("robot_05", "robot_02") if team == "away" else ("robot_02", "robot_05")
    other_team = "home" if team == "away" else "away"
    rows = []
    for i in range(steps):
        phi = phi0 + direction * 0.1 * i
        rx, ry = ball[0] + r * math.cos(phi), ball[1] + r * math.sin(phi)
        tx, ty = hl.own_xy(team, rx, ry)
        bx, by = hl.own_xy(team, *ball)
        ox, oy = hl.own_xy(team, *(opp(i) if opp else (-5.0, 3.0)))
        rows.append(_row(i * 0.1, (bx, by), [(name, team, tx, ty, dec), (other, other_team, ox, oy, "assist")]))
    return rows


class HighlightsTests(unittest.TestCase):
    def test_drop_stray_lead_row(self):
        import highlights as H
        rows = [{"wall": 0.0}] + [{"wall": 6.8 + 0.1 * i} for i in range(10)]
        self.assertEqual(H.drop_stray_lead(rows), rows[1:])
        self.assertEqual(H.drop_stray_lead(rows[1:]), rows[1:])

    def setUp(self):
        import highlights
        self.h = highlights

    def test_goal_side_and_touchline_orbits_both_teams(self):
        # ball (1,-2) in the own frame, robot ahead of it at 0.2 rad: the own goal side is the CCW arc (docs sketch)
        for team in ("away", "home"):
            goal = self.h.detect_orbits(_orbit_rows(team, +1))
            self.assertEqual(len(goal), 1, team)
            self.assertEqual((goal[0]["side"], goal[0]["dir"], goal[0]["team"]), ("goal", 1, team))
            self.assertEqual(goal[0]["end"], "behind")
            self.assertTrue(2.0 < goal[0]["behind_s"] < 3.5, goal[0]["behind_s"])
            self.assertFalse(goal[0]["lost"])
            short = self.h.detect_orbits(_orbit_rows(team, -1))
            self.assertEqual(len(short), 1, team)
            self.assertEqual((short[0]["side"], short[0]["dir"]), ("touchline", -1))

    def test_mirrored_ball_flips_the_goal_side_direction(self):
        # ball on the left (y = +2): the own-goal arc is CW
        rows = self.h.detect_orbits(_orbit_rows("away", -1, ball=(1.0, 2.0), phi0=-0.2))
        self.assertEqual((rows[0]["side"], rows[0]["dir"]), ("goal", -1))

    def test_orbit_needs_the_decision_family_and_ends_when_it_leaves(self):
        self.assertEqual(self.h.detect_orbits(_orbit_rows("away", +1, dec="assist")), [])
        rows = _orbit_rows("away", +1)
        for r in rows[10:]:
            r["robots"][0]["decision"] = "kick"
        o = self.h.detect_orbits(rows)
        self.assertEqual((len(o), o[0]["end"], o[0]["behind_s"]), (1, "left_family", None))

    def test_orbit_not_started_when_behind_or_far(self):
        # already behind the ball (phi near the spot behind): no moment
        import scenario as sc
        beh = sc.behind_angle((1.0, -2.0))
        self.assertEqual(self.h.detect_orbits(_orbit_rows("away", +1, phi0=beh, steps=5)), [])
        self.assertEqual(self.h.detect_orbits(_orbit_rows("away", +1, r=2.0)), [])

    def test_lost_the_ball_when_an_opponent_gets_within_half_a_metre(self):
        rows = self.h.detect_orbits(_orbit_rows("away", +1, opp=lambda i: (1.0, -2.0) if i > 5 else (-5.0, 3.0)))
        self.assertTrue(rows[0]["lost"])

    def test_no_clear_side_for_a_tiny_sweep(self):
        o = self.h.detect_orbits(_orbit_rows("away", +1, steps=40))
        rows = _orbit_rows("away", +1, steps=40)
        for i, r in enumerate(rows):  # robot hovers at the start angle
            r["robots"][0]["x"], r["robots"][0]["y"] = rows[0]["robots"][0]["x"], rows[0]["robots"][0]["y"]
        hov = self.h.detect_orbits(rows)
        self.assertEqual(len(o), 1)
        self.assertEqual(hov[0]["side"], "none")

    def test_goal_detection_and_scorer(self):
        rows = [_row(i * 0.1, (0.0, 0.0), [("robot_02", "home", 0, 0, "x"), ("robot_05", "away", 1, 0, "x")],
                     score=(0, 1 if i >= 50 else 0)) for i in range(80)]
        g = self.h.detect_goals(rows)
        self.assertEqual([(e["team"], e["t0"], e["score"], e["goal_x_w"]) for e in g], [("away", 5.0, "0-1", 7.0)])

    def test_shot_detection(self):
        def ball_rows(vx, vy, x0, y0, n=3, t0=0.0, start=0):
            return [_row(t0 + i * 0.1, (x0 + vx * 0.1 * i, y0 + vy * 0.1 * i), [("robot_02", "home", x0 - 0.3, y0, "kick")],
                         vel=(vx, vy)) for i in range(n)]
        # toward +x (team A's goal to attack), on target
        shot = self.h.detect_shots(ball_rows(4.0, 0.1, 3.0, 0.2))
        self.assertEqual([(s["team"], s["robot"], s["goal_x_w"]) for s in shot], [("home", "robot_02", -7.0)])
        # a slow roll, a wide one, and one that would cross too late
        self.assertEqual(self.h.detect_shots(ball_rows(1.5, 0.0, 3.0, 0.0)), [])
        self.assertEqual(self.h.detect_shots(ball_rows(4.0, 0.0, 3.0, 2.5)), [])
        self.assertEqual(self.h.detect_shots(ball_rows(2.1, 0.0, -6.0, 0.0)), [])
        # toward -x is team B's; two within 2 s are one shot, a third 3 s later is another
        rows = ball_rows(-4.0, 0.0, -3.0, 0.0, n=3) + ball_rows(-4.0, 0.0, -3.0, 0.0, n=3, t0=1.0) \
            + ball_rows(-4.0, 0.0, -3.0, 0.0, n=3, t0=3.5)
        s = self.h.detect_shots(rows)
        self.assertEqual([(e["team"], e["t0"], e["goal_x_w"]) for e in s], [("away", 0.0, 7.0), ("away", 3.5, 7.0)])

    def test_stats(self):
        rows = _orbit_rows("away", +1)
        o = self.h.detect_orbits(rows) + self.h.detect_orbits(_orbit_rows("home", -1))
        st = self.h.match_stats(rows, o, [], [])
        self.assertEqual((st["away"]["orbits"], st["away"]["goal_side_pct"], st["home"]["goal_side_pct"]), (1, 100.0, 0.0))
        self.assertEqual(st["home"]["got_behind_pct"], 100.0)
        self.assertEqual(st["away"]["lost_pct"], 0.0)
        self.assertIsNone(self.h.match_stats(rows, [], [], [])["away"]["goal_side_pct"])
        # the away robot hugs the ball: it has the possession; the ball is at x ~ 1 in A's frame, B's own goal at +7
        self.assertGreater(st["away"]["possession_pct"], 90)
        self.assertAlmostEqual(st["away"]["possession_pct"] + st["home"]["possession_pct"], 100.0, places=1)

    def test_world_frame_camera_puts_the_own_goal_at_the_bottom(self):
        self.assertEqual(self.h.attack_azimuth("away"), 0.0)     # B's own frame is the world: attacks +x
        self.assertEqual(self.h.attack_azimuth("home"), 180.0)   # A attacks world -x
        self.assertEqual((self.h.own_goal_world_x("away"), self.h.own_goal_world_x("home")), (-7.0, 7.0))
        self.assertEqual(self.h.world_xy(2.0, -1.0), (-2.0, 1.0))
        self.assertEqual(self.h.full_match_shot(0, 10)["camera"]["azimuth"], 0.0)

    def test_build_clips_for_an_orbit(self):
        for team, az, goal in (("away", 0.0, -7.0), ("home", 180.0, 7.0)):
            ev = self.h.detect_orbits(_orbit_rows(team, +1))[0]
            clips = self.h.build_clips(ev, 100.0, 103.0, 0.0, 500.0)
            self.assertEqual([c["angle"] for c in clips], ["wide", "close-up 0.5x", "behind robot"])
            wide, close, behind = (c["shot"] for c in clips)
            self.assertEqual((wide["camera"]["type"], wide["camera"]["azimuth"], wide["camera"]["elevation"]), ("free", az, -70.0))
            self.assertEqual(close["camera"]["type"], "track")
            self.assertEqual(close["camera"]["body"], ev["robot"])
            self.assertEqual(behind["camera"]["robot"], ev["robot"])
            self.assertEqual(close["speed"], 0.5)
            for s in (wide, close, behind):
                self.assertEqual(s["guard"], {"own_goal_x": goal})   # orbits only
                self.assertEqual((s["focus_robot"], s["trail_s"]), (ev["robot"], 5.0))
                self.assertLess(s["t0"], s["t1"])
            # the world-frame ball is the rotated trace ball (team B: its own frame)
            self.assertEqual(ev["ball_w0"], self.h.world_xy(*self.h.own_xy(team, 1.0, -2.0)))

    def test_build_clips_for_a_shot_and_the_log_span(self):
        ev = {"kind": "shot", "team": "home", "robot": "robot_02", "ball_w0": (1.0, 0.5), "goal_x_w": -7.0}
        clips = self.h.build_clips(ev, 10.0, 10.0, 8.0, 50.0)
        self.assertEqual([c["angle"] for c in clips], ["wide", "behind the goal"])
        self.assertEqual(clips[0]["shot"]["camera"]["azimuth"], 180.0)
        goal_cam = clips[1]["shot"]["camera"]
        self.assertEqual(goal_cam["azimuth"], 0.0)    # camera behind the -x goal looks along +x
        self.assertGreaterEqual(clips[0]["shot"]["t0"], 8.0)   # clamped into the log
        for c in clips:   # goals and shots carry no ball -> own goal line
            self.assertNotIn("guard", c["shot"])
        ev["kind"] = "goal"
        self.assertTrue(all("guard" not in c["shot"] for c in self.h.build_clips(ev, 10.0, 10.0, 8.0, 50.0)))

    def test_selection_prefers_team_b_and_the_contrasting_orbits(self):
        def orb(team, side, behind, lost, i):
            return {"kind": "orbit", "team": team, "side": side, "behind_s": behind, "lost": lost, "i0": i, "i1": i + 5,
                    "t0": float(i), "t1": float(i + 5)}
        orbits = [orb("home", "touchline", 8.0, True, 1), orb("away", "goal", 2.0, False, 2),
                  orb("away", "touchline", 6.0, True, 3), orb("away", "none", None, False, 4)]
        base = self.h.select_highlights([dict(o) for o in orbits], [], [], "baseline", max_orbits=2)
        self.assertEqual([o["i0"] for o in base], [2, 3])
        var = self.h.select_highlights([dict(o) for o in orbits], [], [], "variant", max_orbits=1)
        self.assertEqual([o["i0"] for o in var], [2])
        goals = [{"kind": "goal", "team": "away", "i0": 40, "t0": 4.0}]
        shots = [{"kind": "shot", "team": "away", "i0": 38, "t0": 3.8, "speed": 5.0},
                 {"kind": "shot", "team": "home", "i0": 90, "t0": 9.0, "speed": 3.0}]
        sel = self.h.select_highlights([], goals, shots, "baseline")
        self.assertEqual([e["kind"] for e in sel], ["goal", "shot"])   # the shot in the goal's window is not repeated

    def test_event_text(self):
        o = {"kind": "orbit", "team": "away", "role": "striker", "side": "goal", "behind_s": 2.4, "lost": False}
        self.assertEqual(self.h.event_text(o, "main", "PR"), "Team B (PR) striker - orbit: goal side, behind in 2.4 s")
        o.update(team="home", side="touchline", behind_s=None, lost=True)
        self.assertEqual(self.h.event_text(o, "main", "PR"),
                         "Team A (main) striker - orbit: touchline side, did not get behind, lost the ball")

    def test_clock_text_is_a_drawtext_expansion(self):
        t = self.h.clock_text(75.0, 0.5)
        self.assertIn("%{eif:trunc((75.000+t*0.5)/60):d:2}", t)

    def test_state_log_times_and_row_mapping(self):
        import json
        import struct
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "meta.json").write_text(json.dumps({"nq": 2, "robots": [{"name": "robot_01"}]}))
            with open(d / "state.bin", "wb") as f:
                f.write(b"ZLST" + struct.pack("<Ii", 1, 2))
                for i in range(10):   # sim time 100 + i/30, wall 1000 + i/30 * 2 (a slow sim)
                    f.write(struct.pack("<dddd", 100 + i / 30, 1000 + i / 15, 0.0, 0.0))
            sl = self.h.StateLog(d)
            self.assertAlmostEqual(sl.first, 100.0)
            self.assertAlmostEqual(sl.sim_of_wall(1000 + 4 / 15), 100 + 4 / 30)
            rows = [{"t": 0.0, "wall": 1000.0}, {"t": 0.1, "wall": 1000.2}, {"t": 5.0}]
            sims = self.h.rows_sim_times(rows, sl.first, sl.last, sl.sim_of_wall)
            self.assertAlmostEqual(sims[1], 100 + 0.1)      # 0.2 s of wall = 0.1 s of sim
            self.assertAlmostEqual(sims[2], 105.0)          # no wall stamp: first + t, not clamped into the log
            self.assertIsNone(self.h.coverage_problem(rows[:2], sl))
            late = [{"t": 0.0, "wall": 990.0}, {"t": 0.1, "wall": 1000.1}]    # the log starts 10 s after the first row
            self.assertIn("starts 10.0 s after", self.h.coverage_problem(late, sl))
            early = [{"t": 0.0, "wall": 1000.0}, {"t": 0.1, "wall": 1010.0}]  # and ends 9 s before the last
            self.assertIn("ends", self.h.coverage_problem(early, sl))
            # a reset (sim time going back) is refused
            with open(d / "state.bin", "ab") as f:
                f.write(struct.pack("<dddd", 50.0, 1001.0, 0.0, 0.0))
            with self.assertRaises(SystemExit) as cm:
                self.h.StateLog(d)
            self.assertIn("decreases", str(cm.exception))

    def test_stats_table_and_headline(self):
        rows = _orbit_rows("away", +1)
        o = self.h.detect_orbits(rows)
        st = self.h.match_stats(rows, o, [], [])
        ms = [{"n": 1, "b_name": "main", "stats": st}, {"n": 2, "b_name": "PR", "stats": st}]
        table = self.h.stats_table_lines(ms, "main")
        self.assertEqual(len(table), 1 + len(self.h.cells(st["away"])))
        self.assertIn("M2 B (PR)", table[0])
        head = self.h.headline_lines(ms[0], ms[1], "main")
        self.assertTrue(any(l.startswith("striker: goal side %") and "100 (1/1)" in l for l in head))
        self.assertTrue(any(l.startswith("all players: goal side %") for l in head))
        import re
        self.assertFalse(any(re.search(r"[+-]\d+\.\d\d", l) for l in head), head)   # change column: at most 1 decimal

    def test_striker_stats_are_separate_from_keeper_clearances(self):
        rows = _orbit_rows("away", +1)
        o = self.h.detect_orbits(rows) + self.h.detect_orbits(_orbit_rows("away", -1, dec="clear_adjust"))
        self.assertEqual(sorted(x["decision"] for x in o), ["adjust", "clear_adjust"])
        st = self.h.match_stats(rows, o, [], [])["away"]
        self.assertEqual((st["orbits"], st["striker"]["orbits"]), (2, 1))
        self.assertEqual((st["goal_side_pct"], st["striker"]["goal_side_pct"]), (50.0, 100.0))
        self.assertEqual((st["striker"]["sided"], st["striker"]["goal_side_k"]), (1, 1))
        cells = {lbl: txt for lbl, txt, _ in self.h.cells(st)}
        self.assertEqual(cells["striker: goal side %"], "100 (1/1)")
        self.assertEqual(cells["all players: goal side %"], "50 (1/2)")
        self.assertEqual(cells["striker: with a clear side"], "1")
        # no striker moments at all: dashes, not a crash
        none = self.h.match_stats(rows, [], [], [])["away"]
        self.assertEqual(dict((l, t) for l, t, _ in self.h.cells(none))["striker: goal side %"], "-")

    def test_summary_label_is_not_prefixed_twice(self):
        m = {"n": 1, "label": "Match 1: main vs main", "meta": {}, "chosen": [], "kind": "baseline", "b_name": "main",
             "stats": self.h.match_stats(_orbit_rows("away", +1), [], [], [])}
        md = self.h.summary_md([m], "main", None)
        self.assertIn("- Match 1: main vs main (", md)
        self.assertNotIn("Match 1: Match 1", md)
        m["label"] = "baseline"
        self.assertIn("- Match 1: baseline (", self.h.summary_md([m], "main", None))

    def test_clip_duration_is_the_frame_count_sim_replay_renders(self):
        import math as mt
        # sim_replay.cc: n = max(1, ceil((t1 - t0) / speed * fps)), plus lround(hold_s * fps) frozen frames
        self.assertEqual(self.h.replay_frames(10.0, 14.01, 1.0), 121)         # 4.01 s * 30 = 120.3
        self.assertEqual(self.h.replay_frames(10.0, 14.01, 0.5), 241)         # 8.02 s * 30 = 240.6
        self.assertEqual(self.h.replay_frames(10.0, 14.0, 0.5), 240)
        self.assertEqual(self.h.replay_frames(10.0, 14.0004, 1.0), 120)       # rounded to 3 decimals first
        self.assertEqual(self.h.replay_frames(10.0, 10.0, 1.0), 1)
        self.assertEqual(self.h.replay_frames(10.0, 14.0, 1.0, hold_s=0.5), 135)
        ev = {"kind": "orbit", "team": "away", "role": "striker", "robot": "robot_05", "ball_w0": (0.0, 0.0),
              "robot_w0": (1.0, 0.0)}
        for sim0, sim1 in ((100.0, 103.01), (100.123, 104.777), (50.0, 50.0)):
            for c in self.h.build_clips(ev, sim0, sim1, 0.0, 500.0):
                sh = c["shot"]
                n = max(1, mt.ceil((sh["t1"] - sh["t0"]) / sh["speed"] * self.h.FPS))
                self.assertEqual(c["frames"], n, c["angle"])
                self.assertAlmostEqual(c["dur"], n / self.h.FPS)

    def test_goal_is_anchored_before_the_stoppage(self):
        sims = [100.0, 100.1, 135.4, 135.5]    # a 35 s READY/SET stoppage after row 1
        goal = {"kind": "goal", "i0": 2, "i1": 2}
        self.assertEqual(self.h.event_sims(goal, sims), (100.1, 100.1))
        self.assertEqual(self.h.event_sims({"kind": "shot", "i0": 2, "i1": 3}, sims), (135.4, 135.5))

    def test_clock_over_stoppages(self):
        # two PLAYING stretches: sim 100..110 is match 0..10 s, a 30 s stoppage, then sim 140..150 is match 10..20 s
        rows = [{"t": 0.1 * i} for i in range(200)]
        sims = [100 + 0.1 * i + (30.0 if i >= 100 else 0.0) for i in range(200)]
        segs = self.h.match_segments(rows, sims)
        self.assertEqual(len(segs), 2)
        self.assertAlmostEqual(segs[1][2], 10.0)
        # inside one stretch: one running clock, starting at the match time of the window start
        plan = self.h.clock_plan(segs, 102.0, 106.0, 1.0)
        self.assertEqual(len(plan), 1)
        self.assertEqual(plan[0][3], True)
        self.assertAlmostEqual(plan[0][2], 2.0 + 0.0, places=1)
        # a window across the stoppage at half speed: running, frozen (at 10 s), running again from 10 s
        plan = self.h.clock_plan(segs, 108.0, 142.0, 0.5)
        self.assertEqual([p[3] for p in plan], [True, False, True])
        self.assertAlmostEqual(plan[0][2], 8.0, places=1)
        self.assertAlmostEqual(plan[1][2], 9.9, places=1)
        self.assertAlmostEqual(plan[2][2], 10.0, places=1)
        self.assertAlmostEqual(plan[0][1], plan[1][0])
        self.assertAlmostEqual(plan[2][1], 68.0)     # 34 sim s at 0.5x
        # before the first row the clock is frozen at 0
        pre = self.h.clock_plan(segs, 90.0, 102.0, 1.0)
        self.assertEqual((pre[0][2], pre[0][3]), (0.0, False))
        self.assertTrue(pre[1][3])

    def test_resolve_prefix(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "m_1.trace.jsonl").write_text("")
            self.assertEqual(self.h.resolve_prefix(d), d / "m_1")
            self.assertEqual(self.h.resolve_prefix(d / "m_1.trace.jsonl"), d / "m_1")

    # ---- crosses ----
    def _cross_rows(self, team, struck=True, reach=None, blip=False, goal=False, steps=60):
        """The kicker of `team` (decision cross on rows 5-14, own frame) kicks the ball from (3, -2) at row 10 with
        own-frame velocity (1.12, 0.92): 2.5 s later (row 35) it is at (5.8, 0.3). reach: 'mate' | 'opp' puts that robot
        on the ball from row 30."""
        names = {"away": ("robot_05", "robot_06", "robot_02"), "home": ("robot_02", "robot_03", "robot_05")}[team]
        other = "home" if team == "away" else "away"
        rows = []
        for i in range(steps):
            k = max(0, i - 10)
            bo = (3.0 + 1.12 * 0.1 * k, -2.0 + 0.92 * 0.1 * k) if struck else (3.0, -2.0)
            vo = (1.12, 0.92) if struck and i >= 10 else (0.0, 0.0)
            dec = "cross" if 5 <= i <= 14 and not (blip and i in (8, 9)) else "assist"
            own = {names[0]: (bo[0] - 0.3, bo[1]), names[1]: (-4.0, 3.0), names[2]: (-3.0, -3.0)}
            if reach and i >= 30:
                own[names[1] if reach == "mate" else names[2]] = bo
            tr = lambda xy: self.h.own_xy(team, *xy)
            robots = [(names[0], team, *tr(own[names[0]]), dec), (names[1], team, *tr(own[names[1]]), "assist"),
                      (names[2], other, *tr(own[names[2]]), "assist")]
            rows.append(_row(i * 0.1, tr(bo), robots, vel=tr(vo),
                             score=(0, 0) if not goal or i < 45 else ((0, 1) if team == "away" else (1, 0))))
        return rows

    def test_cross_struck_and_frames_for_both_teams(self):
        for team in ("away", "home"):
            c = self.h.detect_crosses(self._cross_rows(team))
            self.assertEqual(len(c), 1, team)
            c = c[0]
            self.assertEqual((c["team"], c["i0"], c["i1"], c["struck"], c["strike_i"]), (team, 5, 14, True, 10))
            self.assertEqual(c["kick_own"], (3.0, -2.0))
            self.assertAlmostEqual(c["end_own"][0], 5.8)
            self.assertAlmostEqual(c["end_own"][1], 0.3)
            self.assertAlmostEqual(c["target_dist"], 0.34)   # from (5.95, 0): length 14, penalty dist 2.1
            self.assertEqual(c["next_touch"], "none")
            self.assertIsNone(c["goal"])
            # the world frame is team B's own frame: B's cross starts at (3, -2), A's at the rotated spot
            kick_w = (3.0, -2.0) if team == "away" else (-3.0, 2.0)
            self.assertEqual(c["ball_w0"], kick_w)
            self.assertEqual(c["target_w"], (5.95, 0.0) if team == "away" else (-5.95, 0.0))

    def test_cross_not_struck(self):
        for team in ("away", "home"):
            c = self.h.detect_crosses(self._cross_rows(team, struck=False))
            self.assertEqual(len(c), 1)
            self.assertEqual((c[0]["struck"], c[0]["strike_i"], c[0]["target_dist"], c[0]["next_touch"]),
                             (False, None, None, None))

    def test_cross_blip_is_merged_and_other_decisions_are_not_crosses(self):
        c = self.h.detect_crosses(self._cross_rows("away", blip=True))
        self.assertEqual((len(c), c[0]["i0"], c[0]["i1"]), (1, 5, 14))
        rows = self._cross_rows("away")
        for r in rows:
            for b in r["robots"]:
                b["decision"] = "kick" if b["decision"] == "cross" else b["decision"]
        self.assertEqual(self.h.detect_crosses(rows), [])
        rows = self._cross_rows("away")   # two stretches 1 s apart stay two crosses
        for i in range(25, 28):
            rows[i]["robots"][0]["decision"] = "cross"
        self.assertEqual(len(self.h.detect_crosses(rows)), 2)

    def test_cross_who_touched_it_next_and_goal(self):
        for team in ("away", "home"):
            for reach, want in (("mate", "teammate"), ("opp", "opponent"), (None, "none")):
                c = self.h.detect_crosses(self._cross_rows(team, reach=reach))[0]
                self.assertEqual(c["next_touch"], want, (team, reach))
            c = self.h.detect_crosses(self._cross_rows(team, reach="mate", goal=True))[0]
            self.assertEqual(c["goal"], team)   # the goal at row 45 is 3.5 s after the strike
            self.assertEqual(c["next_robot"], {"away": "robot_06", "home": "robot_03"}[team])

    def test_cross_stats_selection_and_text(self):
        rows = self._cross_rows("away", reach="mate", goal=True)
        goals = self.h.detect_goals(rows)
        crosses = self.h.detect_crosses(rows) + self.h.detect_crosses(self._cross_rows("home", reach="opp"))
        crosses += self.h.detect_crosses(self._cross_rows("away", struck=False))
        st = self.h.cross_stats(crosses, goals)
        self.assertEqual((st["away"]["crosses"], st["away"]["struck"], st["away"]["teammate_pct"], st["away"]["goals_8s"],
                          st["away"]["goals"]), (2, 1, 100.0, 1, 1))
        self.assertEqual((st["home"]["opponent_pct"], st["home"]["teammate_pct"], st["home"]["target_dist_median_m"]),
                         (100.0, 0.0, 0.34))
        sel = self.h.select_crosses(crosses, goals, max_crosses=2)
        self.assertEqual([e["kind"] for e in sel], ["cross", "cross", "goal"])
        self.assertTrue(all(e.get("struck", True) for e in sel))   # the unstruck one is the one dropped
        self.assertEqual([e["kind"] for e in self.h.select_crosses(crosses, goals, 2, with_goals=False)], ["cross", "cross"])
        self.assertEqual(self.h.event_text(crosses[0], "main", "PR #12"),
                         "Team B (PR #12) striker - cross from (3.0, -2.0): ball to (5.8, 0.3), 0.3 m from the target, "
                         "teammate reached it, goal for Team B")
        self.assertIn("intercepted by Team B", self.h.event_text(crosses[1], "main", "PR #12"))
        self.assertTrue(self.h.event_text(crosses[2], "main", "PR #12").endswith("ball not struck"))

    def test_build_clips_for_a_cross(self):
        for team, az in (("away", 0.0), ("home", 180.0)):
            ev = self.h.detect_crosses(self._cross_rows(team))[0]
            ev["sim_k"] = 101.0
            clips = self.h.build_clips(ev, 100.5, 101.4, 0.0, 500.0)
            self.assertEqual([c["angle"] for c in clips], ["wide", "close-up 0.5x", "ball follow", "behind the kicker"])
            wide, close, follow, behind = (c["shot"] for c in clips)
            self.assertEqual((wide["camera"]["azimuth"], wide["camera"]["elevation"]), (az, -65.0))
            self.assertEqual((wide["t0"], wide["t1"]), (97.5, 105.0))        # 3 s before the stretch, 4 s after the strike
            kick, tgt = ev["ball_w0"], ev["target_w"]
            self.assertEqual(wide["camera"]["lookat"][:2], [(kick[0] + tgt[0]) / 2, (kick[1] + tgt[1]) / 2])
            self.assertEqual((close["speed"], close["t0"], close["t1"]), (0.5, 99.5, 102.0))
            self.assertEqual((close["camera"]["type"], close["camera"]["body"], close["camera"]["distance"],
                              close["camera"]["elevation"]), ("track", ev["robot"], 2.0, -20.0))
            self.assertEqual(follow["camera"]["body"], "soccer_ball")
            self.assertEqual((follow["t0"], follow["t1"]), (101.0, 104.0))
            self.assertEqual(behind["camera"]["robot"], ev["robot"])
            for s in (wide, close, follow, behind):
                self.assertEqual(s["target"], [tgt[0], tgt[1]])
                self.assertNotIn("guard", s)
                self.assertEqual((s["focus_robot"], s["trail_s"]), (ev["robot"], 5.0))


class MatchCompareTests(unittest.TestCase):
    def test_brain_problems(self):
        import match_compare as mc
        main, pr = "/w/main", "/w/pr"
        ok = {"/w/main/install/brain/lib/brain/brain_node", "/w/pr/install/brain/lib/brain/brain_node"}
        self.assertEqual(mc.brain_problems(ok, main, pr), [])
        self.assertEqual(mc.brain_problems({"/w/main/install/b"}, main, main), [])
        self.assertIn("no brain_node ran from /w/pr", mc.brain_problems({"/w/main/install/b"}, main, pr))
        self.assertTrue(mc.brain_problems({"/w/other/install/b"} | ok, main, pr))
        self.assertTrue(mc.brain_problems(set(), main, pr))


class MatchCompareFilesTests(unittest.TestCase):
    def test_reuse_and_set_aside(self):
        import tempfile
        import match_compare as mc
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            self.assertFalse(mc.match_complete(out, "match1"))
            (out / "match1_1.json").write_text("{}")
            (out / "match1_1.trace.jsonl").write_text("{}\n")
            (out / "match1_1.state").mkdir()
            self.assertFalse(mc.match_complete(out, "match1"))          # no state.bin yet
            (out / "match1_1.state" / "state.bin").write_bytes(b"ZLST" + b"\0" * 8)
            self.assertFalse(mc.match_complete(out, "match1"))          # header only
            (out / "match1_1.state" / "state.bin").write_bytes(b"ZLST" + b"\0" * 8 + b"x" * 40)
            self.assertTrue(mc.match_complete(out, "match1"))
            (out / "match2_1.trace.jsonl").write_text("{}\n")
            moved = mc.set_aside(out, "match1")
            self.assertEqual(len(moved), 3)
            self.assertTrue((out / "match1_1.state.failed" / "state.bin").exists())
            self.assertFalse((out / "match1_1.json").exists())
            self.assertTrue((out / "match2_1.trace.jsonl").exists())    # another match is left alone
            (out / "match1_1.json").write_text("{}")                    # a second failure replaces the old .failed
            mc.set_aside(out, "match1")
            self.assertTrue((out / "match1_1.json.failed").exists())

    def test_seed_must_be_positive(self):
        import match_compare as mc
        for bad in ("0", "-3"):
            argv = ["match_compare.py", "--main", "/x", "--pr", "/y", "--out", "/z", "--seed", bad]
            old, sys.argv = sys.argv, argv
            try:
                with self.assertRaises(SystemExit) as cm:
                    mc.main()
                self.assertEqual(cm.exception.code, 2)
            finally:
                sys.argv = old


class AbMatchSeedTests(unittest.TestCase):
    def test_statelog_and_seed_options_exist(self):
        src = (HERE / "ab_match.py").read_text()
        for s in ('"--seed"', '"--statelog"', "statelog_dir", "/sim/statelog", "def statelog_start"):
            self.assertIn(s, src)


if __name__ == "__main__":
    unittest.main()
