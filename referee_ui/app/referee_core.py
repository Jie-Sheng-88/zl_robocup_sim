#!/usr/bin/env python3
"""Referee machine (Game Controller) simulator -- the single implementation of the HL v12 protocol/state machine (owned by referee_ui).

Replicates the HL (Humanoid League) v12 layout of robocup_demo/src/game_controller/include/RoboCupGameControlData.h,
and sends 688-byte packets at 5 Hz to the UDP port that game_controller_node listens on
(default 127.0.0.1:3838). This file belongs to referee_ui and depends only on the
standard library, so it can be packaged on its own with the whole referee_ui directory; sim_console/app/referee.py is a forwarding compatibility layer
(the old style `from referee import ...` still works); protocol/state-machine changes only go into this file.

3+3 modeling: playersPerTeam is given by the caller (multi-robot 3 / single robot 4); each player's penalty can be
set independently (WS patch keys penalize_our_players / penalize_opp_players, lists replace the whole set;
the old boolean penalize_our is kept for compatibility, mapped to the player_id slot); unused slots (players_per_team+1..11)
are always filled with PENALTY_SUBSTITUTE -- brain's liveCount/gcAliveCount iterate over all 11 slots counting
PENALTY_NONE, so after filling the count equals the real number of players on the field.

Self-check (no ROS environment needed): python3 referee_ui/app/referee_core.py --selfcheck
"""

from __future__ import annotations

import ctypes
import socket
import threading
import time

# ---------------------------------------------------------------------------
# Constants (aligned with RoboCupGameControlData.h / SPLCoachMessage.h)
# ---------------------------------------------------------------------------
SPL_COACH_MESSAGE_SIZE = 253
HL_MAX_NUM_PLAYERS = 11

GAMECONTROLLER_PORT = 3838
GAMECONTROLLER_STRUCT_HEADER = b"RGme"
HL_GAMECONTROLLER_STRUCT_VERSION = 12

TEAM_CYAN = 0
TEAM_MAGENTA = 1
DROPBALL = 255

GAME_ADULT = 1

STATE_INITIAL = 0
STATE_READY = 1
STATE_SET = 2
STATE_PLAYING = 3
STATE_FINISHED = 4

STATE2_NORMAL = 0
STATE2_PENALTYSHOOT = 1
STATE2_OVERTIME = 2
STATE2_TIMEOUT = 3
STATE2_DIRECT_FREEKICK = 4
STATE2_INDIRECT_FREEKICK = 5
STATE2_PENALTYKICK = 6
STATE2_CORNER_KICK = 7
STATE2_GOAL_KICK = 8
STATE2_THROW_IN = 9

PENALTY_NONE = 0
PENALTY_SUBSTITUTE = 14   # filler for unused slots: brain only counts PENALTY_NONE as alive players
PENALTY_MANUAL = 15

STATE_NAMES = {
    STATE_INITIAL: "INITIAL",
    STATE_READY: "READY",
    STATE_SET: "SET",
    STATE_PLAYING: "PLAYING",
    STATE_FINISHED: "FINISHED",
}

SECONDARY_NAMES = {
    STATE2_NORMAL: "NONE",
    STATE2_TIMEOUT: "TIMEOUT",
    STATE2_DIRECT_FREEKICK: "DIRECT_FREEKICK",
    STATE2_INDIRECT_FREEKICK: "INDIRECT_FREEKICK",
    STATE2_PENALTYKICK: "PENALTY_KICK",
    STATE2_CORNER_KICK: "CORNER_KICK",
    STATE2_GOAL_KICK: "GOAL_KICK",
    STATE2_THROW_IN: "THROW_IN",
}

# Duration (seconds) of each phase of the automatic timeline, following the historical timing of the early fake referee implementation (fake_referee.cpp)
TIMELINE = [
    (STATE_INITIAL, 5, "INITIAL 备场"),
    (STATE_READY, 10, "READY 入场站位"),
    (STATE_SET, 5, "SET 静止待哨"),
    (STATE_PLAYING, 60, "PLAYING 比赛"),
    (STATE_FINISHED, 3, "FINISHED 结束"),
]

# Automatic sub-state timing for out-of-bounds calls (aligned with Brain gameSubStateMap): 0=STOP 1=GET_READY 2=SET.
# Out of bounds -> STOP (ball placement) -> GET_READY (both teams position) -> SET (still, waiting for the whistle) -> clear the secondary
# state and resume play; Brain's isFreekickKickingOff window then takes over the kick.
# With begin_freekick(wait_kicker=True), GET_READY does not advance after a fixed 6s: it waits for
# the in-position signal from note_kicker_ready() (kicking side in place) and then enters SET immediately;
# FREEKICK_READY_TIMEOUT is the fallback release limit (None = wait forever; the timeout prevents a faulty robot from hanging the match).
FREEKICK_STAGES = [(0, 1.5), (1, 6.0), (2, 2.5)]
FREEKICK_READY_TIMEOUT = 30.0

# Goal restart ceremony (aligned with the real GC: goal -> conceding side kicks off -> READY -> SET -> PLAYING;
# durations match the READY/SET phases of TIMELINE)
GOAL_RESTART_STAGES = [(STATE_READY, 10.0), (STATE_SET, 5.0)]

# In-position gate for the goal restart (P0 = manual release): after a goal, READY no longer waits blindly for 10s but
# waits for the "all robots back in position" release signal (panel button / HTTP {"cmd":"goal_ready"}),
# and enters SET when the signal arrives (SET keeps its full duration). At the moment of a goal most robots are still in the opponent half with velocity already
# zeroed, so pure timer-based advancing inevitably leads to "SET/PLAYING before getting back", hence the gate:
#   GOAL_READY_MIN_HOLD   minimum hold (prevents "not moved at all" right at the goal being judged as in position immediately)
#   GOAL_READY_TIMEOUT    fallback release limit (prevents a faulty robot from hanging the match forever)
#   GOAL_READY_WAIT_DEFAULT off by default: sim_console has no operator, so it keeps the original fixed-timer behavior;
#                         the referee-machine panel enables it explicitly via gc_ui.py
GOAL_READY_MIN_HOLD = 3.0
GOAL_READY_TIMEOUT = 30.0
GOAL_READY_WAIT_DEFAULT = False


# ---------------------------------------------------------------------------
# HL v12 structs (ctypes replica; _pack_=1 matches the C layout byte for byte)
# ---------------------------------------------------------------------------
class HlRobotInfo(ctypes.LittleEndianStructure):
    _pack_ = 1
    _fields_ = [
        ("penalty", ctypes.c_uint8),             # penalty state
        ("secsTillUnpenalised", ctypes.c_uint8),  # estimated seconds remaining until unpenalized
        ("numberOfWarnings", ctypes.c_uint8),
        ("yellowCardCount", ctypes.c_uint8),
        ("redCardCount", ctypes.c_uint8),
        ("goalKeeper", ctypes.c_uint8),
    ]


class HlTeamInfo(ctypes.LittleEndianStructure):
    _pack_ = 1
    _fields_ = [
        ("teamNumber", ctypes.c_uint8),
        ("fieldPlayerColour", ctypes.c_uint8),
        ("score", ctypes.c_uint8),
        ("penaltyShot", ctypes.c_uint8),
        ("singleShots", ctypes.c_uint16),
        ("coachSequence", ctypes.c_uint8),
        ("coachMessage", ctypes.c_uint8 * SPL_COACH_MESSAGE_SIZE),
        ("coach", HlRobotInfo),
        ("players", HlRobotInfo * HL_MAX_NUM_PLAYERS),
    ]


class HlRoboCupGameControlData(ctypes.LittleEndianStructure):
    _pack_ = 1
    _fields_ = [
        ("header", ctypes.c_char * 4),
        ("version", ctypes.c_uint16),
        ("packetNumber", ctypes.c_uint8),
        ("playersPerTeam", ctypes.c_uint8),
        ("gameType", ctypes.c_uint8),
        ("state", ctypes.c_uint8),
        ("firstHalf", ctypes.c_uint8),
        ("kickOffTeam", ctypes.c_uint8),
        ("secondaryState", ctypes.c_uint8),
        # Note: on the C side this is char[4] (signed). brain uses byte1 directly as an index into
        # {STOP, GET_READY, SET}, so byte1 must stay within 0..2, otherwise memory is accessed out of bounds.
        ("secondaryStateInfo", ctypes.c_uint8 * 4),
        ("dropInTeam", ctypes.c_uint8),
        ("dropInTime", ctypes.c_uint16),
        ("secsRemaining", ctypes.c_uint16),
        ("secondaryTime", ctypes.c_uint16),
        ("teams", HlTeamInfo * 2),
    ]


def selfcheck() -> bool:
    """Self-check of struct size and key offsets; returns whether it passed."""
    expected = {
        "HlRobotInfo": (6, 6),
        "HlTeamInfo": (332, 332),
        "HlRoboCupGameControlData": (688, 688),
    }
    ok = True
    print("== 裁判机结构体自检（对齐 RoboCupGameControlData.h，无 pack 的 C 布局） ==")
    for name, (want, _) in expected.items():
        cls = {"HlRobotInfo": HlRobotInfo, "HlTeamInfo": HlTeamInfo,
               "HlRoboCupGameControlData": HlRoboCupGameControlData}[name]
        got = ctypes.sizeof(cls)
        flag = "OK " if got == want else "FAIL"
        if got != want:
            ok = False
        print(f"  [{flag}] sizeof({name}) = {got}（期望 {want}）")

    offsets = {
        "version": 4,
        "state": 9,
        "secondaryStateInfo": 13,
        "secsRemaining": 20,
        "teams": 24,
    }
    for field, want in offsets.items():
        got = getattr(HlRoboCupGameControlData, field).offset
        flag = "OK " if got == want else "FAIL"
        if got != want:
            ok = False
        print(f"  [{flag}] offsetof(HlRoboCupGameControlData, {field}) = {got}（期望 {want}）")

    # Build a real packet and check the header, version and total length
    data = HlRoboCupGameControlData()
    ctypes.memset(ctypes.byref(data), 0, ctypes.sizeof(data))
    data.header = GAMECONTROLLER_STRUCT_HEADER
    data.version = HL_GAMECONTROLLER_STRUCT_VERSION
    raw = bytes(data)
    checks = [
        ("包头 = RGme", raw[:4] == b"RGme"),
        ("版本 = 12", raw[4] | (raw[5] << 8) == 12),
        ("总长 = 688", len(raw) == 688),
    ]
    for label, cond in checks:
        flag = "OK " if cond else "FAIL"
        if not cond:
            ok = False
        print(f"  [{flag}] {label}")
    print("自检结果:", "通过" if ok else "失败")
    return ok


# ---------------------------------------------------------------------------
# Referee machine runtime
# ---------------------------------------------------------------------------
class RefereeSim:
    """Referee machine state + 5 Hz UDP send thread; the panel can modify it at runtime."""

    def __init__(self, target: str = "127.0.0.1", port: int = GAMECONTROLLER_PORT,
                 team_id: int = 29, opponent_team_id: int = 30,
                 player_id: int = 1, players_per_team: int = 4):
        # RLock: while _run holds the lock it calls build_packet()/snapshot() again (both lock internally);
        # a plain Lock would self-deadlock on the first send round, blocking the snapshot interface as well.
        self._lock = threading.RLock()
        self.target = target
        self.port = port
        self.team_id = team_id
        self.opponent_team_id = opponent_team_id
        self.player_id = player_id
        self.players_per_team = players_per_team

        # Runtime-adjustable state (defaults: sending enabled, manual INITIAL)
        self.enabled = True
        self.auto = False
        self.state = STATE_INITIAL
        self.secs_remaining = 600
        self.secondary_state = STATE2_NORMAL
        self.secondary_sub = 0                    # 0..2 -> STOP / GET_READY / SET
        self.kick_off_team = team_id              # team_id / opponent / DROPBALL
        self.our_score = 0
        self.opp_score = 0
        # Per-player penalties (1..players_per_team can be set independently; other slots are always SUBSTITUTE)
        self.penalize_our_players = set()
        self.penalize_opp_players = set()

        # Automatic timeline cursor
        self._phase_index = 0
        self._phase_start = time.monotonic()

        # Free-kick automatic timing cursor (None = no out-of-bounds call in progress)
        self._fk_stage = None
        self._fk_stage_start = 0.0
        self._fk_wait_kicker = False    # True = GET_READY waits for the kicking side to be in position (chosen by begin_freekick)
        self._fk_kicker_ready = False   # in-position signal (note_kicker_ready) received

        # Goal restart ceremony cursor (None = no restart; when auto is on, the timeline advances it instead)
        self._gr_stage = None
        self._gr_stage_start = 0.0

        # Goal restart in-position gate: _gr_wait_ready = READY currently waiting for release,
        # _gr_ready = release signal received, _gr_gate_start = gate start time (shared by both advance paths)
        self.wait_goal_ready = GOAL_READY_WAIT_DEFAULT
        self.goal_ready_min_hold = GOAL_READY_MIN_HOLD
        self.goal_ready_timeout = GOAL_READY_TIMEOUT
        self._gr_wait_ready = False
        self._gr_ready = False
        self._gr_gate_start = 0.0

        # Match clock cursor: secs_remaining only counts down in real time during PLAYING
        self._clock_last = time.monotonic()
        self._clock_acc = 0.0

        self._packet_number = 0
        self._sent_count = 0
        self._last_send_ts = 0.0
        self._send_error_count = 0
        self._sock = None
        self._thread = None
        self._stop = threading.Event()

    # -- Lifecycle ----------------------------------------------------------
    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="referee-udp", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    # -- Panel interaction ----------------------------------------------------------
    def update(self, patch: dict) -> None:
        """Apply a patch submitted by the panel; invalid values are ignored."""
        with self._lock:
            # Manual panel intervention in the match flow takes over the free-kick/restart-ceremony timing (clears the auto-advance cursors)
            if any(k in patch for k in ("state", "secondary_state", "kick_off_team")):
                self._fk_stage = None
                self._fk_wait_kicker = False
                self._fk_kicker_ready = False
                self._gr_stage = None
                self._gr_wait_ready = False
                self._gr_ready = False
            if "enabled" in patch:
                self.enabled = bool(patch["enabled"])
            if "wait_goal_ready" in patch:
                self.wait_goal_ready = bool(patch["wait_goal_ready"])
            if "goal_ready_min_hold" in patch:
                try:
                    self.goal_ready_min_hold = max(0.0, float(patch["goal_ready_min_hold"]))
                except (TypeError, ValueError):
                    pass
            if "goal_ready_timeout" in patch:
                # None = no fallback (not recommended: a faulty robot would hang the match forever)
                try:
                    v = patch["goal_ready_timeout"]
                    self.goal_ready_timeout = None if v is None else max(0.0, float(v))
                except (TypeError, ValueError):
                    pass
            if "auto" in patch:
                new_auto = bool(patch["auto"])
                if new_auto and not self.auto:
                    # Re-time aligned to the phase of the current state; the restart ceremony is advanced by the timeline instead
                    # (an already-waiting in-position gate is kept: _advance_auto is subject to the gate as well)
                    self._phase_index = 0
                    for i, (st, _d, _n) in enumerate(TIMELINE):
                        if st == self.state:
                            self._phase_index = i
                            break
                    self._phase_start = time.monotonic()
                    self._gr_stage = None
                elif not new_auto and self.auto and self._gr_wait_ready:
                    # When auto is turned off, hand the waiting gate over to the one-shot sequence to avoid getting stuck in READY
                    self._gr_stage = 0
                    self._gr_stage_start = time.monotonic()
                self.auto = new_auto
            if "state" in patch:
                try:
                    st = int(patch["state"])
                except (TypeError, ValueError):
                    st = -1
                if st in STATE_NAMES:
                    self.state = st
                    self.auto = False  # manually setting the state exits the automatic timeline
            if "secs_remaining" in patch:
                # Clock decoupled from the automatic timeline: manually applied values no longer switch the state cycle
                try:
                    self.secs_remaining = max(0, min(65535, int(patch["secs_remaining"])))
                except (TypeError, ValueError):
                    pass
            if "secondary_state" in patch:
                try:
                    ss = int(patch["secondary_state"])
                except (TypeError, ValueError):
                    ss = -1
                if ss in SECONDARY_NAMES:
                    self.secondary_state = ss
                    self.secondary_sub = 0
            if "secondary_sub" in patch:
                try:
                    self.secondary_sub = max(0, min(2, int(patch["secondary_sub"])))
                except (TypeError, ValueError):
                    pass
            if "kick_off_team" in patch:
                try:
                    kt = int(patch["kick_off_team"])
                except (TypeError, ValueError):
                    kt = -1
                if kt in (self.team_id, self.opponent_team_id, DROPBALL):
                    self.kick_off_team = kt
            if "our_score" in patch:
                try:
                    self.our_score = max(0, min(255, int(patch["our_score"])))
                except (TypeError, ValueError):
                    pass
            if "opp_score" in patch:
                try:
                    self.opp_score = max(0, min(255, int(patch["opp_score"])))
                except (TypeError, ValueError):
                    pass
            # Per-player penalties: the list form replaces the whole set; compatible with the old boolean penalize_our (mapped to player_id)
            if "penalize_our" in patch:
                if bool(patch["penalize_our"]):
                    self.penalize_our_players.add(self.player_id)
                else:
                    self.penalize_our_players.discard(self.player_id)
            if "penalize_our_players" in patch:
                parsed = self._parse_players(patch["penalize_our_players"])
                if parsed is not None:
                    self.penalize_our_players = parsed
            if "penalize_opp_players" in patch:
                parsed = self._parse_players(patch["penalize_opp_players"])
                if parsed is not None:
                    self.penalize_opp_players = parsed

    # -- Free-kick automatic timing ----------------------------------------------------
    def begin_freekick(self, secondary_state: int, team: int, wait_kicker: bool = False) -> None:
        """Entry point for an out-of-bounds call: sets the secondary state and the possession side, and starts the sub-state automatic timing.

        With wait_kicker=True, GET_READY does not advance after a fixed duration but waits for
        the in-position signal from note_kicker_ready() (kicking side in place) before entering SET --
        "free kicks don't run on a timer; move to the next step once the players are in position".
        """
        with self._lock:
            if secondary_state not in SECONDARY_NAMES or secondary_state < STATE2_DIRECT_FREEKICK:
                return
            self.secondary_state = secondary_state
            self.secondary_sub = 0
            if team in (self.team_id, self.opponent_team_id):
                self.kick_off_team = team
            self._fk_stage = 0
            self._fk_stage_start = time.monotonic()
            self._fk_wait_kicker = bool(wait_kicker)
            self._fk_kicker_ready = False

    def note_kicker_ready(self) -> None:
        """Kicking-side in-position signal (from an external judge such as match_official, or the panel operator):
        releases the waiting GET_READY and enters SET immediately."""
        with self._lock:
            self._fk_kicker_ready = True

    def note_goal_ready(self) -> None:
        """In-position release signal for the goal restart (panel "in position -> release" / external judging program):
        releases the waiting READY and enters SET immediately."""
        with self._lock:
            self._gr_ready = True

    def _goal_gate_open(self, now: float) -> bool:
        """Whether the goal-restart READY gate releases; the caller must hold the lock.

        When not enabled (wait_goal_ready=False, or not currently a goal restart) it always releases, keeping the old
        fixed-timer behavior. When enabled, both must hold: the minimum hold has elapsed + the release signal was received;
        when the fallback timeout is reached it releases forcibly, so a faulty robot cannot hang the match.
        """
        if not self._gr_wait_ready:
            return True
        if now - self._gr_gate_start < self.goal_ready_min_hold:
            return False
        if self._gr_ready:
            return True
        return (self.goal_ready_timeout is not None
                and now - self._gr_gate_start >= self.goal_ready_timeout)

    def cancel_freekick(self) -> None:
        """Interrupt the free-kick timing and resume normal play (goal / reset / manual intervention / leaving PLAYING)."""
        with self._lock:
            self._fk_stage = None
            self._fk_wait_kicker = False
            self._fk_kicker_ready = False
            if self.secondary_state >= STATE2_DIRECT_FREEKICK:
                self.secondary_state = STATE2_NORMAL
            self.secondary_sub = 0

    def _advance_freekick(self, now: float) -> None:
        """Advance the free-kick sub-state timing; the caller must hold the lock.

        wait_kicker mode: GET_READY (stage 1) ignores the duration -- it waits until the in-position signal is received
        (or the fallback timeout FREEKICK_READY_TIMEOUT) and then enters SET immediately; SET still keeps its full duration.
        """
        if self._fk_stage is None:
            return
        if self.state != STATE_PLAYING or not self.enabled:
            self.cancel_freekick()
            return
        while self._fk_stage is not None:
            sub, dur = FREEKICK_STAGES[self._fk_stage]
            self.secondary_sub = sub
            if self._fk_wait_kicker and sub == 1:
                if not self._fk_kicker_ready:
                    if (FREEKICK_READY_TIMEOUT is not None
                            and now - self._fk_stage_start >= FREEKICK_READY_TIMEOUT):
                        self._fk_kicker_ready = True    # fallback release, prevents hanging the match forever
                    else:
                        return                          # GET_READY waiting for the kicking side to be in position
                # Go once in position: enter SET immediately, using the current time as the phase start (SET gets its full duration)
                self._fk_stage += 1
                self._fk_stage_start = now
                if self._fk_stage >= len(FREEKICK_STAGES):
                    self._fk_stage = None
                    self.secondary_state = STATE2_NORMAL
                    self.secondary_sub = 0
                    self._fk_wait_kicker = False
                    self._fk_kicker_ready = False
                continue
            if now - self._fk_stage_start < dur:
                return
            self._fk_stage_start += dur
            self._fk_stage += 1
            if self._fk_stage >= len(FREEKICK_STAGES):
                # Timing finished: ball is in place; clear the secondary state and resume play
                self._fk_stage = None
                self.secondary_state = STATE2_NORMAL
                self.secondary_sub = 0
                self._fk_wait_kicker = False
                self._fk_kicker_ready = False

    # -- Goal scoring / restart ceremony -----------------------------------------------
    def apply_goal(self, our_goals: int, opp_goals: int) -> None:
        """Goal scoring: add to the score + swap kick-off (the conceding side kicks off) + restart ceremony.

        When enabled and in PLAYING, enter the restart ceremony (READY -> (in-position release) -> SET -> PLAYING);
        in other states only the score and kick-off are settled (if another goal happens during the ceremony, the original ceremony continues).
        """
        with self._lock:
            self.our_score = min(255, self.our_score + max(0, int(our_goals)))
            self.opp_score = min(255, self.opp_score + max(0, int(opp_goals)))
            # Swap kick-off: we score -> opponent kicks off; opponent scores -> we kick off
            if our_goals:
                self.kick_off_team = self.opponent_team_id
            elif opp_goals:
                self.kick_off_team = self.team_id
            # A goal ends any out-of-bounds call in progress (back to the normal restart flow)
            self.secondary_state = STATE2_NORMAL
            self.secondary_sub = 0
            self._fk_stage = None
            self._fk_wait_kicker = False
            self._fk_kicker_ready = False
            if self.enabled and self.state == STATE_PLAYING:
                self.begin_goal_restart()   # RLock is re-entrant

    def begin_goal_restart(self, wait_ready: "bool | None" = None) -> None:
        """Goal restart entry point: clear penalties, set the state to READY (kick-off for the conceding side is set by the caller).

        auto on: align the automatic timeline to the READY phase milestone (then _advance_auto
        advances READY -> SET -> PLAYING); auto off: advanced by the _gr_stage one-shot sequence.

        With wait_ready=True, READY on both advance paths ignores the duration -- it waits for
        the release signal from note_goal_ready() (or the fallback timeout) and then enters SET immediately;
        None = use the instance setting wait_goal_ready (panel default on, sim_console default off).
        """
        with self._lock:
            self.secondary_state = STATE2_NORMAL
            self.secondary_sub = 0
            self._fk_stage = None
            self._fk_wait_kicker = False
            self._fk_kicker_ready = False
            self._gr_wait_ready = bool(self.wait_goal_ready if wait_ready is None
                                       else wait_ready)
            self._gr_ready = False
            self._gr_gate_start = time.monotonic()
            self.state = STATE_READY
            if self.auto:
                self._gr_stage = None
                self._phase_index = 0
                for i, (st, _d, _n) in enumerate(TIMELINE):
                    if st == STATE_READY:
                        self._phase_index = i
                        break
                self._phase_start = time.monotonic()
            else:
                self._gr_stage = 0
                self._gr_stage_start = time.monotonic()

    def _advance_goal_restart(self, now: float) -> None:
        """Advance the goal-restart ceremony one-shot sequence (used when auto is off); the caller must hold the lock."""
        if self._gr_stage is None:
            return
        if not self.enabled:
            self._gr_stage = None   # stopping sending means the operator takes over
            self._gr_wait_ready = False
            self._gr_ready = False
            return
        while self._gr_stage is not None:
            st, dur = GOAL_RESTART_STAGES[self._gr_stage]
            self.state = st
            if st == STATE_READY:
                if not self._goal_gate_open(now):
                    return                      # READY waiting for in-position release / fallback timeout
                if self._gr_wait_ready:
                    # Go once in position: use the release time as the SET start; SET keeps its full duration
                    self._gr_wait_ready = False
                    self._gr_stage += 1
                    self._gr_stage_start = now
                    if self._gr_stage >= len(GOAL_RESTART_STAGES):
                        self._gr_stage = None
                        self.state = STATE_PLAYING
                    continue
            if now - self._gr_stage_start < dur:
                return
            self._gr_stage_start += dur
            self._gr_stage += 1
            if self._gr_stage >= len(GOAL_RESTART_STAGES):
                self._gr_stage = None
                self.state = STATE_PLAYING

    # -- Per-player penalties --------------------------------------------------------
    def _parse_players(self, values):
        """Parse a list of player numbers into a valid set (1..players_per_team); invalid input returns None (ignored)."""
        try:
            items = list(values)
        except TypeError:
            return None
        out = set()
        for v in items:
            try:
                n = int(v)
            except (TypeError, ValueError):
                continue
            if 1 <= n <= self.players_per_team:
                out.add(n)
        return out

    def _penalty_slots(self, penalized: set) -> list:
        """Penalty values for the 11 slots: 1..players_per_team depend on the penalized set; unused slots are always SUBSTITUTE.

        Unused slots must not be NONE: brain's liveCount/gcAliveCount iterate over all
        HL_MAX_NUM_PLAYERS slots counting PENALTY_NONE; only after filling is the expected player count obtained.
        """
        slots = []
        for i in range(HL_MAX_NUM_PLAYERS):
            if i >= self.players_per_team:
                slots.append(PENALTY_SUBSTITUTE)
            elif (i + 1) in penalized:
                slots.append(PENALTY_MANUAL)
            else:
                slots.append(PENALTY_NONE)
        return slots

    # -- Packet construction --------------------------------------------------------
    def build_packet(self) -> bytes:
        """Build a 688-byte HL v12 packet from the current state."""
        with self._lock:
            data = HlRoboCupGameControlData()
            ctypes.memset(ctypes.byref(data), 0, ctypes.sizeof(data))
            data.header = GAMECONTROLLER_STRUCT_HEADER
            data.version = HL_GAMECONTROLLER_STRUCT_VERSION
            data.packetNumber = self._packet_number & 0xFF
            data.playersPerTeam = self.players_per_team
            data.gameType = GAME_ADULT
            data.state = self.state
            data.firstHalf = 1
            data.kickOffTeam = self.kick_off_team
            data.secondaryState = self.secondary_state

            sub = self.secondary_sub if self.secondary_state >= STATE2_DIRECT_FREEKICK else 0
            sub = max(0, min(2, sub))
            info_team = self.kick_off_team if self.secondary_state >= STATE2_DIRECT_FREEKICK else 0
            for i, b in enumerate((info_team & 0xFF, sub & 0xFF, 0, 0)):
                data.secondaryStateInfo[i] = b

            data.dropInTeam = DROPBALL
            data.dropInTime = 0xFFFF
            data.secsRemaining = self.secs_remaining & 0xFFFF
            data.secondaryTime = 0

            our = data.teams[0]
            our.teamNumber = self.team_id
            our.fieldPlayerColour = TEAM_CYAN
            our.score = min(self.our_score, 255)
            for i, pen in enumerate(self._penalty_slots(self.penalize_our_players)):
                our.players[i].penalty = pen
                if pen == PENALTY_MANUAL:
                    our.players[i].secsTillUnpenalised = 40

            opp = data.teams[1]
            opp.teamNumber = self.opponent_team_id
            opp.fieldPlayerColour = TEAM_MAGENTA
            opp.score = min(self.opp_score, 255)
            for i, pen in enumerate(self._penalty_slots(self.penalize_opp_players)):
                opp.players[i].penalty = pen
                if pen == PENALTY_MANUAL:
                    opp.players[i].secsTillUnpenalised = 40

            return bytes(data)

    # -- Internal: match clock ----------------------------------------------------
    def _advance_clock(self, now: float) -> None:
        """Match clock: counts down in real time only during PLAYING (with sending enabled); reaching zero ends the half.

        Decoupled from the automatic timeline -- regardless of the auto switch, the clock runs whenever in PLAYING.
        The caller must hold the lock.
        """
        dt = now - self._clock_last
        self._clock_last = now
        if self.state != STATE_PLAYING or not self.enabled or self.secs_remaining <= 0:
            self._clock_acc = 0.0
            return
        self._clock_acc += dt
        whole = int(self._clock_acc)
        if whole <= 0:
            return
        self._clock_acc -= whole
        self.secs_remaining = max(0, self.secs_remaining - whole)
        if self.secs_remaining == 0:
            # Time is up: the half ends; stop the automatic timeline and wait for the operator to reset
            self.state = STATE_FINISHED
            self.auto = False

    # -- Internal: automatic timeline --------------------------------------------------
    def _advance_auto(self, now: float) -> None:
        """Advance the automatic timeline (state cycle only; no longer rewrites the match clock); the caller must hold the lock."""
        while True:
            idx = self._phase_index % len(TIMELINE)
            _state, dur, _name = TIMELINE[idx]
            if _state == STATE_READY and self._gr_wait_ready:
                # The goal-restart READY milestone is also subject to the in-position gate (the auto path must not advance blindly)
                if not self._goal_gate_open(now):
                    return
                self._gr_wait_ready = False
                self._phase_index = (idx + 1) % len(TIMELINE)
                self._phase_start = now
                self.state = TIMELINE[self._phase_index][0]
                continue
            if now - self._phase_start < dur:
                break
            self._phase_index = (idx + 1) % len(TIMELINE)
            self._phase_start += dur
            self.state = TIMELINE[self._phase_index][0]

    # -- Internal: send thread ----------------------------------------------------
    def _run(self) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        next_send = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                if self.auto:
                    self._advance_auto(now)
                self._advance_freekick(now)
                self._advance_goal_restart(now)
                self._advance_clock(now)
                enabled = self.enabled
                self._packet_number = (self._packet_number + 1) & 0xFF
                packet = self.build_packet() if enabled else None
            if packet is not None:
                try:
                    self._sock.sendto(packet, (self.target, self.port))
                    self._sent_count += 1
                    self._last_send_ts = now
                except OSError:
                    self._send_error_count += 1
            next_send += 0.2
            sleep = next_send - time.monotonic()
            if sleep > 0:
                self._stop.wait(sleep)
            else:
                next_send = time.monotonic()

    # -- Snapshot --------------------------------------------------------------
    def snapshot(self) -> dict:
        with self._lock:
            now = time.monotonic()
            age = (now - self._last_send_ts) if self._last_send_ts else None
            gate_elapsed = (now - self._gr_gate_start) if self._gr_wait_ready else None
            return {
                "enabled": self.enabled,
                "auto": self.auto,
                "state": self.state,
                "state_name": STATE_NAMES.get(self.state, "?"),
                "secs_remaining": self.secs_remaining,
                "secondary_state": self.secondary_state,
                "secondary_name": SECONDARY_NAMES.get(self.secondary_state, "?"),
                "secondary_sub": self.secondary_sub,
                "freekick_stage": self._fk_stage,
                "waiting_kicker": bool(self._fk_wait_kicker and self._fk_stage == 1
                                       and not self._fk_kicker_ready),
                "kicker_ready": self._fk_kicker_ready,
                "goal_restart_stage": self._gr_stage,
                # Goal restart in-position gate (P0: manual release)
                "wait_goal_ready": self.wait_goal_ready,
                "goal_ready_waiting": self._gr_wait_ready,
                "goal_ready": self._gr_ready,
                "goal_ready_elapsed": (round(gate_elapsed, 1)
                                       if gate_elapsed is not None else None),
                "goal_ready_timeout_in": (
                    round(max(0.0, self.goal_ready_timeout - gate_elapsed), 1)
                    if gate_elapsed is not None and self.goal_ready_timeout is not None
                    else None),
                "kick_off_team": self.kick_off_team,
                "our_score": self.our_score,
                "opp_score": self.opp_score,
                "penalize_our": self.player_id in self.penalize_our_players,
                "penalize_our_players": sorted(self.penalize_our_players),
                "penalize_opp_players": sorted(self.penalize_opp_players),
                "players_per_team": self.players_per_team,
                "our_penalty_slots": self._penalty_slots(self.penalize_our_players),
                "opp_penalty_slots": self._penalty_slots(self.penalize_opp_players),
                "team_id": self.team_id,
                "opponent_team_id": self.opponent_team_id,
                "player_id": self.player_id,
                "target": f"{self.target}:{self.port}",
                "sent_count": self._sent_count,
                "send_error_count": self._send_error_count,
                "last_send_age": round(age, 2) if age is not None else None,
            }


if __name__ == "__main__":
    import argparse
    import sys

    parser = argparse.ArgumentParser(description="裁判机模拟器（referee_core）")
    parser.add_argument("--selfcheck", action="store_true", help="结构体尺寸自检后退出")
    parser.add_argument("--target", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=GAMECONTROLLER_PORT)
    parser.add_argument("--team-id", type=int, default=29)
    args = parser.parse_args()

    if args.selfcheck:
        sys.exit(0 if selfcheck() else 1)

    ref = RefereeSim(target=args.target, port=args.port, team_id=args.team_id)
    ref.update({"auto": True, "enabled": True})
    ref.start()
    print(f"裁判机模拟器已启动 -> {args.target}:{args.port}（自动时间线，Ctrl+C 退出）")
    try:
        while True:
            time.sleep(1)
            snap = ref.snapshot()
            print(f"  [{snap['state_name']:>8}] 剩余 {snap['secs_remaining']:>3}s "
                  f"二级 {snap['secondary_name']:<16} 比分 {snap['our_score']}:{snap['opp_score']} "
                  f"已发送 {snap['sent_count']}")
    except KeyboardInterrupt:
        ref.stop()
        print("\n已停止")
