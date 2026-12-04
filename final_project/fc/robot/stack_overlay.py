#!/usr/bin/env python3
"""Per-start stack overlay (SPEC v1.1 stack options): one builder for every walker setting fcctl may
change without a rebuild. Generalises imu/heading_hold.py (whose policy helpers it reuses).

Options (any combination; each start gets a fresh OUT_DIR = RUN_DIR/overlay):
  --speed-cap X        0.30..1.50 m/s (1.5 = the policy's trained vx range). Sets the walker's `max_vx_forward` and `speed_cap` (the
                       jump-slot walk cap, which also caps vy) to X. neural_controller.cpp (mts,
                       lines 652-693): command_clip (policy, vx +-1.5) -> max_vx_forward /
                       max_vx_backward -> jump-slot cap (speed_cap if > 0, else the JSON walk cap
                       0.49 with game_buttons false). max_vx_backward is --back-cap's.
                       Stock: neural_controller_default and its L1+R1 partner _default_alt.
  --back-cap X         0.30..0.60 m/s (stock config 0.3; notes/walker-backward.md). Sets the walker's
                       `max_vx_backward` to X on the same walkers as --speed-cap (stock: also inserted into
                       _default_alt, which has none). Must not exceed the effective speed cap (--speed-cap, else
                       0.49): the jump-slot cap clips backward vx too. Absent = unchanged (0.3).
  --heading-hold off   the policy copy with heading_hold.kp = 0 (imu/heading_hold.py), walkers
                       pointed at it.
  --liedown on         stock only: load an inactive `neural_controller_liedown`, a second instance
                       of the installed NeuralController plugin whose policy is legacy_walk_policy.json
                       with only default_joint_pos replaced by LIE_POSE, init_duration LIEDOWN_INIT_S
                       and a fade-in so long the policy never acts. Activating it (STRICT switch from
                       the walker) runs the controller's own init blend: current pose -> LIE_POSE at
                       init_kps/init_kds (7.5/0.25, the same as standing up), then holds at the JSON
                       kp/kd (5.0/0.25, below the walker's 5.5). fcctl `down` uses it before deactivating.
                       Verified in MuJoCo: sim/liedown_sim.py. Gains/limits are never widened (checked).
                       Also appends it to the stock estop_controller's `controller_names` (a parameter read
                       from this config, joy_utils estop_controller.cpp), so gamepad R3 deactivates it mid-blend
                       (on_deactivate: kp 0, kd estop_kd = the usual damped drop). The blend itself ignores
                       /emergency_stop (update() returns from the init branch first), so deactivation is the
                       only abort. Appended last: switch_button_indices (X/O/...) still map to the same names.
  --lean on            stock only: drop nodes FC v1 does not use from the launch's node list (heat, CPU,
                       DDS traffic): foxglove_bridge (websocket viewer) and camera_node (camera_ros
                       1400x1050 RGB888; FC v1 sees the field from the laptop's overhead camera). Their Node
                       definitions stay, only the list entries are commented out. Nothing on the walking path
                       changes: robot_state_publisher (publishes /robot_description, which ros2_control_node
                       reads), ros2_control_node, every spawner, joy_node and estop_controller stay. The
                       inactive policy slots stay too: inactive controllers are not updated (no CPU) and
                       estop_controller/fcctl name them. fcctl's stock default is on.
  --camera on          with --lean on: keep camera_node (the onboard camera, for later use). No effect
                       with --lean off (the stock list already has it).
  --kick on            stock only (default off): the course student slot `neural_controller_student` runs the
                       leg kick, as in the Nov 16 robot kicks: its model_path points to a run-dir copy of
                       policies/leg_kick.json (sha256 pinned: KICK_POLICY_SHA; clips stand_idle, kick_right,
                       kick_left); every other slot parameter stays the course's (blend 2 s + 2 s). Refused if the
                       policy's kp/kd exceed the walker's, its joint limits are wider, or its default_joint_pos is
                       not the walker's stance. The slot is already in the R3 list. drive_bridge.py activates it
                       for a signed laptop kick request (KickPlay); gamepad square also selects it: do not press it.

Run on the Pi with system python3 (PyYAML from ROS). Writes only under OUT_DIR, which must lie inside
--root. Every output is re-read and verified (YAML parsed and compared key by key with the source plus
exactly the intended edits; launch text compared; policies compared) before one JSON line is printed;
any failure exits non-zero and fcctl refuses the start before motion.
"""
from __future__ import annotations

import argparse
import copy
import json
import os
import re
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "imu"))
import heading_hold as hh  # noqa: E402

# Who runs it: fcctl.sh (fc_stack_overlay), inside the detached starter and before the launch; its JSON line becomes
# RUN_DIR/stack.json, which `status`, `down` and `bridge start` read (caps, lie-down and kick records).
# What it changes: new files under OUT_DIR only (config.yaml, launch_fc.py, policy copies). It starts no process and
# talks to no ROS node. The installed stack is only read: the stock config.yaml, launch.py and policies are never
# edited, and a stock file whose src and installed copies differ is a refusal.
# Layout: text edits of the stock config -> policy builders and their checks -> build_stock / verify_stock ->
# build (argument checks, then both) -> CLI. Every refusal is an OverlayError (exit 1 with the message).

SPEED_CAP_RANGE = (0.30, 1.50)            # top = default_policy.json command_clip vx and run_speed_cap
DEFAULT_SPEED_CAP = 0.49                 # stock config.yaml: max_vx_forward / walk cap
BACK_CAP_RANGE = (0.30, 0.60)             # walker-backward.md ladder: 0.3 -> 0.45 (trot) -> 0.6 (fast gait from 0.5)
DEFAULT_BACK_CAP = 0.3                   # stock config.yaml: max_vx_backward
STOCK_WALKERS = ("neural_controller_default", "neural_controller_default_alt")
NEURAL_TYPE = "neural_controller/NeuralController"

LIEDOWN = "neural_controller_liedown"
LIEDOWN_SRC_POLICY = "legacy_walk_policy.json"   # no gait_reference/jump_slot/heading_hold: holds still
LIEDOWN_INIT_S = 2.5
LIEDOWN_FADE_S = 100000.0                        # policy output x t/100000: < 1e-3 rad for a minute
# Lying pose per leg (abduction, hip, knee) for the right legs; left legs are the mirror (negated), front
# and back alike, as in the stance (0.26, 0, -0.52). Belly on the floor, legs folded clear of it.
LIE_RIGHT = (0.0, 1.6, 0.3)
LIE_POSE = [*LIE_RIGHT, *(-v for v in LIE_RIGHT)] * 2
JOINT_NAMES = [f"leg_{leg}_{j}" for leg in ("front_r", "front_l", "back_r", "back_l") for j in (1, 2, 3)]
ESTOP_NODE = "estop_controller"               # stock joy_utils node: R3 deactivates its controller_names
LAUNCH_NODES_ANCHOR = "    nodes = [\n"
LAUNCH_LIST_ANCHOR = "        default_alt_robot_controller_spawner,\n"
LIEDOWN_SPAWNER = (
    "    # FC v1 gentle lie-down controller (fc/robot/stack_overlay.py), loaded inactive.\n"
    "    fc_liedown_spawner = Node(\n"
    "        package=\"controller_manager\",\n"
    "        executable=\"spawner\",\n"
    "        arguments=[\"%s\", \"--controller-manager\", \"/controller_manager\",\n"
    "                   \"--controller-manager-timeout\", \"30\", \"--service-call-timeout\", \"120\", \"--inactive\"],\n"
    "    )\n\n" % LIEDOWN)
# --lean: launch.py node-list entries commented out (exactly one each, 8-space list indent).
LEAN_NODES = ("foxglove_bridge", "camera_node")
CAMERA_NODE = "camera_node"
LEAN_MARK = "  # FC v1 lean overlay: not launched"

# The leg kick runs in the course's student slot, as in the Nov 16 robot kicks on the course stack (2 of 2 hits):
# the slot keeps its own course parameters (blend 2 s + 2 s, the walker's stance and gains); only its model_path
# points to the pinned kick policy. No new controller, spawner or R3 name (the slot is already in all of them).
KICK = "neural_controller_student"
KICK_SRC_POLICY = os.path.join(HERE, "policies", "leg_kick.json")
# Same bytes as gemini_pupper/tricks/operator/leg_kick/policy.json (robot/tests/test_stack_overlay.py checks it).
KICK_POLICY_SHA = "9c841f2680d0747cb4fd484bd99218e2f661ac5e4257076f0a8027a76e22fc81"
KICK_CLIPS = ("stand_idle", "kick_right", "kick_left")


OverlayError = hh.OverlayError   # one refusal type (exit status 1 with the message) for both modules


def speed_cap_value(text):
    """--speed-cap text -> m/s rounded to 3 places; OverlayError if not a number or outside SPEED_CAP_RANGE."""
    try:
        v = float(text)
    except (TypeError, ValueError):
        raise OverlayError("bad speed cap %r" % (text,)) from None
    if not SPEED_CAP_RANGE[0] <= v <= SPEED_CAP_RANGE[1]:
        raise OverlayError("speed cap %.2f outside %.2f..%.2f" % (v, *SPEED_CAP_RANGE))
    return round(v, 3)


def back_cap_value(text):
    """--back-cap text -> m/s rounded to 3 places; OverlayError if not a number or outside BACK_CAP_RANGE."""
    try:
        v = float(text)
    except (TypeError, ValueError):
        raise OverlayError("bad back cap %r" % (text,)) from None
    if not BACK_CAP_RANGE[0] <= v <= BACK_CAP_RANGE[1]:
        raise OverlayError("back cap %.2f outside %.2f..%.2f" % (v, *BACK_CAP_RANGE))
    return round(v, 3)


def _yaml():
    """PyYAML, or a refusal: without it the written config cannot be parsed and compared."""
    try:
        import yaml
    except ImportError:
        raise OverlayError("PyYAML missing: cannot verify the overlay") from None
    return yaml


# ---------------------------------------------------------------- text edits (minimal diffs)
_TOP = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*:\s*$", re.M)


def _section(text, name):
    """(start, end) of a top-level `name:` block (to the next top-level key or EOF)."""
    m = re.search(r"^%s:\s*\n" % re.escape(name), text, re.M)
    if not m:
        raise OverlayError("config has no top-level section %s" % name)
    nxt = _TOP.search(text, m.end())
    return m.start(), nxt.start() if nxt else len(text)


def set_param(text, section, key, value):
    """Set `key: value` under `section: ros__parameters:` (4-space keys), replacing or inserting."""
    a, b = _section(text, section)
    block = text[a:b]
    line = "    %s: %s" % (key, value)
    pat = re.compile(r"^    %s:.*$" % re.escape(key), re.M)
    n = len(pat.findall(block))
    if n > 1:
        raise OverlayError("%s.%s appears %d times" % (section, key, n))
    if n == 1:
        block = pat.sub(line, block)
    else:
        m = re.search(r"^  ros__parameters:\s*\n", block, re.M)
        if not m:
            raise OverlayError("%s has no ros__parameters" % section)
        block = block[:m.end()] + line + "\n" + block[m.end():]
    return text[:a] + block + text[b:]


def add_manager_type(text, name):
    """Declare controller `name` (type NEURAL_TYPE) first under controller_manager.ros__parameters; a name that is
    already declared is a refusal."""
    a, b = _section(text, "controller_manager")
    block = text[a:b]
    if re.search(r"^    %s:" % re.escape(name), block, re.M):
        raise OverlayError("controller_manager already declares %s" % name)
    m = re.search(r"^  ros__parameters:\s*\n", block, re.M)
    if not m:
        raise OverlayError("controller_manager has no ros__parameters")
    block = block[:m.end()] + "    %s:\n      type: %s\n" % (name, NEURAL_TYPE) + block[m.end():]
    return text[:a] + block + text[b:]


_ESTOP_NAMES = re.compile(r"^    controller_names:[ \t]*\n?[ \t]*\[[^\[\]]*\][ \t]*$", re.M)


def add_estop_name(text, name):
    """Append `name` to estop_controller.controller_names (a YAML flow list, one or several lines)."""
    yaml = _yaml()
    a, b = _section(text, ESTOP_NODE)
    block = text[a:b]
    found = _ESTOP_NAMES.findall(block)
    if len(found) != 1:
        raise OverlayError("%s.controller_names: expected one flow list, found %d" % (ESTOP_NODE, len(found)))
    names = yaml.safe_load(found[0].strip()).get("controller_names")
    if not (isinstance(names, list) and names and all(isinstance(n, str) for n in names)):
        raise OverlayError("%s.controller_names is not a list of names" % ESTOP_NODE)
    if name in names:
        raise OverlayError("%s.controller_names already lists %s" % (ESTOP_NODE, name))
    block = _ESTOP_NAMES.sub(lambda m: "    controller_names: " + json.dumps(names + [name]), block)
    return text[:a] + block + text[b:]


def liedown_policy(src, out):
    """legacy_walk_policy.json with only default_joint_pos = LIE_POSE (text edit of that one array)."""
    text = open(src).read()
    orig = json.loads(text)
    if any(k in orig for k in ("gait_reference", "jump_slot", "heading_hold", "trick")):
        raise OverlayError("%s drives a gait/trick: not usable as a still lie-down policy" % src)
    lo, hi = orig.get("joint_lower_limits"), orig.get("joint_upper_limits")
    if not (isinstance(lo, list) and isinstance(hi, list) and len(lo) == len(hi) == 12):
        raise OverlayError("%s has no 12-joint limits" % src)
    for q, l, h, n in zip(LIE_POSE, lo, hi, JOINT_NAMES):
        if not l < q < h:
            raise OverlayError("lie pose %s=%.2f outside the policy limits [%.2f, %.2f]" % (n, q, l, h))
    pat = re.compile(r'"default_joint_pos"\s*:\s*\[[^\[\]]*\]')
    if len(pat.findall(text)) != 1:
        raise OverlayError("%s: default_joint_pos not found exactly once" % src)
    new = pat.sub('"default_joint_pos": ' + json.dumps(LIE_POSE), text)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w") as f:
        f.write(new)
    return {"policy": os.path.abspath(out), "sha256": hh.sha256(out), "source": src, "source_sha256": hh.sha256(src)}


def _verify_liedown_policy(r, walker_policy):
    """Re-read the written lie-down policy and refuse unless: its bytes are as written; it equals its source
    except default_joint_pos = LIE_POSE; its kp and kd are not above the walker policy's (a missing value refuses);
    its joint limits are not wider than the walker policy's."""
    if hh.sha256(r["policy"]) != r["sha256"]:
        raise OverlayError("lie-down policy changed after writing")
    a, b = json.load(open(r["source"])), json.load(open(r["policy"]))
    if b.get("default_joint_pos") != LIE_POSE:
        raise OverlayError("lie-down policy default_joint_pos is not LIE_POSE")
    a.pop("default_joint_pos")
    b.pop("default_joint_pos")
    if a != b:
        raise OverlayError("lie-down policy differs from its source beyond default_joint_pos")
    w = json.load(open(walker_policy))
    if not (b.get("kp", 1e9) <= w.get("kp", 0) and b.get("kd", 1e9) <= w.get("kd", 0)):
        raise OverlayError("lie-down policy gains (kp %s kd %s) exceed the walker's (kp %s kd %s)"
                           % (b.get("kp"), b.get("kd"), w.get("kp"), w.get("kd")))
    for x, y in ((b["joint_lower_limits"], w["joint_lower_limits"]), (w["joint_upper_limits"], b["joint_upper_limits"])):
        if any(p < q - 1e-9 for p, q in zip(x, y)):
            raise OverlayError("lie-down policy joint limits are wider than the walker's")


def kick_policy(src, out, walker_policy):
    """Copy the pinned leg-kick policy into the run (bytes unchanged) after its checks."""
    if hh.sha256(src) != KICK_POLICY_SHA:
        raise OverlayError("%s sha256 is not the pinned %s..." % (src, KICK_POLICY_SHA[:12]))
    _check_kick_policy(json.load(open(src)), walker_policy)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    shutil.copyfile(src, out)
    return {"policy": os.path.abspath(out), "sha256": hh.sha256(out), "source": src}


def _check_kick_policy(k, walker_policy):
    """Refuse a kick policy dict unless: its clips are exactly KICK_CLIPS; kp and kd are not above the walker
    policy's (a missing value refuses); its joint limits are not wider; its default_joint_pos is the walker's
    stance (1e-6 tolerance)."""
    clips = [c.get("name") for c in ((k.get("trick") or {}).get("clips") or []) if isinstance(c, dict)]
    if sorted(clips) != sorted(KICK_CLIPS):
        raise OverlayError("kick policy clips %s, expected %s" % (clips, list(KICK_CLIPS)))
    w = json.load(open(walker_policy))
    if not (k.get("kp", 1e9) <= w.get("kp", 0) and k.get("kd", 1e9) <= w.get("kd", 0)):
        raise OverlayError("kick policy gains (kp %s kd %s) exceed the walker's (kp %s kd %s)"
                           % (k.get("kp"), k.get("kd"), w.get("kp"), w.get("kd")))
    for key in ("joint_lower_limits", "joint_upper_limits", "default_joint_pos"):
        a, b = k.get(key), w.get(key)
        if not (isinstance(a, list) and isinstance(b, list) and len(a) == len(b) == 12):
            raise OverlayError("kick or walker policy has no 12-joint %s" % key)
    # float32 in the kick JSON: 1e-6 tolerance
    if any(p < q - 1e-6 for p, q in zip(k["joint_lower_limits"], w["joint_lower_limits"])) or \
            any(p > q + 1e-6 for p, q in zip(k["joint_upper_limits"], w["joint_upper_limits"])):
        raise OverlayError("kick policy joint limits are wider than the walker's")
    if any(abs(p - q) > 1e-6 for p, q in zip(k["default_joint_pos"], w["default_joint_pos"])):
        raise OverlayError("kick policy default_joint_pos differs from the walker's stance")


def liedown_params(walker_params, policy_path):
    """The lie-down instance's ros__parameters: the walker's, with only these differences."""
    p = copy.deepcopy(walker_params)
    for k in ("chord_partner", "game_buttons", "speed_cap", "max_vx_forward", "max_vx_backward", "reference_tricks"):
        p.pop(k, None)
    p.update(model_path=policy_path, default_joint_pos=list(LIE_POSE), init_duration=LIEDOWN_INIT_S,
             fade_in_duration=LIEDOWN_FADE_S)
    return p


# ---------------------------------------------------------------- stock
def lean_removed(lean, camera):
    """Launch node-list entries the overlay comments out."""
    if lean != "on":
        return []
    return [n for n in LEAN_NODES if not (n == CAMERA_NODE and camera == "on")]


def build_stock(out_dir, speed_cap=None, heading_hold="on", liedown=False, removed=(), back_cap=None, kick=False):
    """Write the overlay into out_dir (config.yaml, launch_fc.py and the policy copies the options need) and return
    the record verify_stock checks. Refuses first if a stock source file differs between the src and the installed
    tree. The config is edited as text (set_param and friends), not re-dumped, so untouched lines stay as they are.
    Nothing is verified here: build() runs verify_stock on the result."""
    yaml = _yaml()
    out_dir = os.path.abspath(out_dir)
    os.makedirs(out_dir, exist_ok=True)
    files = list(hh.STOCK_FILES) + ([LIEDOWN_SRC_POLICY] if liedown else [])
    for name in files:
        if hh.sha256(os.path.join(hh.STOCK_NC, name)) != hh.sha256(os.path.join(hh.STOCK_INSTALLED, name)):
            raise OverlayError("stock %s: src and installed copies differ; refusing" % name)
    r = {"speed_cap": speed_cap, "back_cap": back_cap, "heading_hold": heading_hold, "liedown": None,
         "hh_policy": None, "removed": list(removed), "kick": None}
    cfg = open(os.path.join(hh.STOCK_NC, "config.yaml")).read()
    src_cfg = yaml.safe_load(cfg)
    if heading_hold == "off":
        pol = hh.policy_hh0(os.path.join(hh.STOCK_NC, "default_policy.json"), os.path.join(out_dir, "default_policy-hh0.json"))
        n = cfg.count(hh.STOCK_NEEDLE)
        if not n:
            raise OverlayError("stock config.yaml has no default_policy.json model_path")
        cfg = cfg.replace(hh.STOCK_NEEDLE, json.dumps(pol["policy"]))
        r["hh_policy"] = {**pol, "model_paths_replaced": n}
    if speed_cap is not None:
        for w in STOCK_WALKERS:
            cfg = set_param(cfg, w, "max_vx_forward", repr(float(speed_cap)))
            cfg = set_param(cfg, w, "speed_cap", repr(float(speed_cap)))
    if back_cap is not None:
        for w in STOCK_WALKERS:
            cfg = set_param(cfg, w, "max_vx_backward", repr(float(back_cap)))
    if liedown:
        lp = liedown_policy(os.path.join(hh.STOCK_NC, LIEDOWN_SRC_POLICY), os.path.join(out_dir, "liedown_policy.json"))
        cfg = add_manager_type(cfg, LIEDOWN)
        cfg = add_estop_name(cfg, LIEDOWN)
        params = liedown_params(src_cfg["neural_controller_default"]["ros__parameters"], lp["policy"])
        cfg = cfg.rstrip("\n") + "\n\n\n# FC v1 gentle lie-down (fc/robot/stack_overlay.py)\n" + \
            yaml.safe_dump({LIEDOWN: {"ros__parameters": params}}, sort_keys=False, default_flow_style=None, width=200)
        r["liedown"] = {"controller": LIEDOWN, "pose": LIE_POSE, "init_s": LIEDOWN_INIT_S, "r3_deactivates": True, **lp}
    if kick:
        kp = kick_policy(KICK_SRC_POLICY, os.path.join(out_dir, "kick_policy.json"),
                         os.path.join(hh.STOCK_NC, "default_policy.json"))
        sp = (src_cfg.get(KICK) or {}).get("ros__parameters")
        if not sp or "model_path" not in sp:
            raise OverlayError("stock config.yaml has no %s model_path" % KICK)
        cfg = set_param(cfg, KICK, "model_path", json.dumps(kp["policy"]))
        r["kick"] = {"controller": KICK, "init_s": float(sp["init_duration"]), "fade_s": float(sp["fade_in_duration"]),
                     "clips": list(KICK_CLIPS), "r3_deactivates": True, **kp}
    cfg_path = os.path.join(out_dir, "config.yaml")
    with open(cfg_path, "w") as f:
        f.write(cfg)
    launch = hh.STOCK_LAUNCH_PAT.sub(json.dumps(cfg_path), _stock_launch_src(liedown, removed, kick))
    launch_path = os.path.join(out_dir, "launch_fc.py")
    with open(launch_path, "w") as f:
        f.write(launch)
    r.update(launch=launch_path, config=cfg_path)
    return r


def _stock_launch_src(liedown, removed=(), kick=False):
    """The stock launch.py text with the overlay's launch edits, all but the config path: `removed` node-list
    entries commented out, and for liedown the spawner defined and listed. An anchor not found exactly once is a
    refusal. kick is unused: the kick slot needs no launch change."""
    launch = open(os.path.join(hh.STOCK_NC, "launch.py")).read()
    if len(hh.STOCK_LAUNCH_PAT.findall(launch)) != 1:
        raise OverlayError("stock launch.py layout changed; refusing to patch")
    for name in removed:
        entry = "        %s,\n" % name
        if launch.count(entry) != 1:
            raise OverlayError("stock launch.py node list has no single %s entry; cannot apply --lean" % name)
        launch = launch.replace(entry, "        # %s,%s\n" % (name, LEAN_MARK))
    if liedown:
        if launch.count(LAUNCH_NODES_ANCHOR) != 1 or launch.count(LAUNCH_LIST_ANCHOR) != 1:
            raise OverlayError("stock launch.py node list changed; cannot add the lie-down spawner")
        launch = launch.replace(LAUNCH_NODES_ANCHOR, LIEDOWN_SPAWNER + LAUNCH_NODES_ANCHOR)
        launch = launch.replace(LAUNCH_LIST_ANCHOR, LAUNCH_LIST_ANCHOR + "        fc_liedown_spawner,\n")
    return launch


def expected_stock_config(src, r):
    """The source config dict plus exactly the intended edits (what the overlay must parse to)."""
    exp = copy.deepcopy(src)
    if r["hh_policy"]:
        needle = json.loads(hh.STOCK_NEEDLE)
        for sec in exp.values():
            p = (sec or {}).get("ros__parameters") if isinstance(sec, dict) else None
            if isinstance(p, dict) and p.get("model_path") == needle:
                p["model_path"] = r["hh_policy"]["policy"]
    if r["speed_cap"] is not None:
        for w in STOCK_WALKERS:
            exp[w]["ros__parameters"].update(max_vx_forward=float(r["speed_cap"]), speed_cap=float(r["speed_cap"]))
    if r.get("back_cap") is not None:
        for w in STOCK_WALKERS:
            exp[w]["ros__parameters"]["max_vx_backward"] = float(r["back_cap"])
    if r["liedown"]:
        exp["controller_manager"]["ros__parameters"][LIEDOWN] = {"type": NEURAL_TYPE}
        exp[ESTOP_NODE]["ros__parameters"]["controller_names"].append(LIEDOWN)
        exp[LIEDOWN] = {"ros__parameters": liedown_params(src["neural_controller_default"]["ros__parameters"],
                                                          r["liedown"]["policy"])}
    if r.get("kick"):
        exp[KICK]["ros__parameters"]["model_path"] = r["kick"]["policy"]
    return exp


def verify_stock(r):
    """Re-read what build_stock wrote and refuse (OverlayError) on the first mismatch. Checked: the parsed config
    equals the stock config plus exactly the intended edits; the policy copies (hh0, lie-down, kick); lie-down and
    kick init gains equal the walker's; the R3 list has the lie-down controller last with no switch button on it,
    and covers the kick slot; the caps read back; the launch text equals a fresh rebuild and compiles; removed
    nodes are gone from the node list and the nodes the stack needs are still in it."""
    yaml = _yaml()
    src_text = open(os.path.join(hh.STOCK_NC, "config.yaml")).read()
    src = yaml.safe_load(src_text)
    got = yaml.safe_load(open(r["config"]).read())
    if got != expected_stock_config(src, r):
        raise OverlayError("stock overlay config differs from source + intended edits")
    if r["hh_policy"]:
        hh._verify_policy(r["hh_policy"], os.path.join(hh.STOCK_NC, "default_policy.json"))
        if src_text.count(hh.STOCK_NEEDLE) != r["hh_policy"]["model_paths_replaced"]:
            raise OverlayError("stock config.yaml changed since the overlay was built")
    if r["liedown"]:
        _verify_liedown_policy(r["liedown"], os.path.join(hh.STOCK_NC, "default_policy.json"))
        lp = got[LIEDOWN]["ros__parameters"]
        wp = got["neural_controller_default"]["ros__parameters"]
        if lp["init_kps"] != wp["init_kps"] or lp["init_kds"] != wp["init_kds"]:
            raise OverlayError("lie-down init gains differ from the walker's")
        ep = got[ESTOP_NODE]["ros__parameters"]
        names, buttons = ep["controller_names"], ep.get("switch_button_indices") or []
        if names[-1] != LIEDOWN or names.count(LIEDOWN) != 1 or len(buttons) > len(names) - 1:
            raise OverlayError("R3 list: %s must be last and no switch button may select it" % LIEDOWN)
    if r.get("kick"):
        k = r["kick"]
        if hh.sha256(k["policy"]) != k["sha256"] or k["sha256"] != KICK_POLICY_SHA:
            raise OverlayError("kick policy changed after copying or is not the pinned policy")
        _check_kick_policy(json.load(open(k["policy"])), os.path.join(hh.STOCK_NC, "default_policy.json"))
        kp, wp = got[KICK]["ros__parameters"], got["neural_controller_default"]["ros__parameters"]
        if kp.get("init_kps") != wp.get("init_kps") or kp.get("init_kds") != wp.get("init_kds") \
                or kp.get("default_joint_pos") != wp.get("default_joint_pos"):
            raise OverlayError("kick slot init gains or stance differ from the walker's")
        if KICK not in got[ESTOP_NODE]["ros__parameters"]["controller_names"]:
            raise OverlayError("R3 list does not cover %s" % KICK)
    if r["speed_cap"] is not None:
        for w in STOCK_WALKERS:
            p = got[w]["ros__parameters"]
            if not (p["max_vx_forward"] == p["speed_cap"] == r["speed_cap"]):
                raise OverlayError("speed cap not applied to %s" % w)
    if r.get("back_cap") is not None:
        for w in STOCK_WALKERS:
            if got[w]["ros__parameters"].get("max_vx_backward") != r["back_cap"]:
                raise OverlayError("back cap not applied to %s" % w)
    hh._same(r["launch"], hh.STOCK_LAUNCH_PAT.sub(json.dumps(r["config"]),
                                                   _stock_launch_src(bool(r["liedown"]), r.get("removed", []),
                                                                     bool(r.get("kick")))),
             "stock overlay launch")
    text = open(r["launch"]).read()
    compile(text, r["launch"], "exec")
    listed = _node_list(text)
    for name in r.get("removed", []):
        if name in listed:
            raise OverlayError("lean overlay still launches %s" % name)
    for name in ("robot_state_publisher", "control_node", "joy_node", "joy_util_node",
                 "joint_state_broadcaster_spawner", "imu_sensor_broadcaster_spawner"):
        if name in text and name not in listed:
            raise OverlayError("overlay dropped %s from the node list" % name)
    return True


def _node_list(text):
    """Names in the launch's `nodes = [...]` list, comments stripped."""
    m = re.search(r"^    nodes = \[\n(.*?)^    \]", text, re.M | re.S)
    if not m:
        raise OverlayError("launch has no nodes = [...] list")
    body = "\n".join(line.split("#", 1)[0] for line in m.group(1).splitlines())
    return set(re.findall(r"[A-Za-z_][A-Za-z0-9_]*", body))


def build(kind, out_dir, root, speed_cap=None, heading_hold="on", liedown=False, lean="off", camera="off",
          back_cap=None, kick=False):
    """Build + verify one overlay inside root. Returns the JSON-able record."""
    if heading_hold not in ("on", "off"):
        raise OverlayError("heading hold must be on|off")
    if lean not in ("on", "off") or camera not in ("on", "off"):
        raise OverlayError("lean and camera must be on|off")
    if speed_cap is not None:
        speed_cap = speed_cap_value(speed_cap)
    if back_cap is not None:
        back_cap = back_cap_value(back_cap)
        top = speed_cap if speed_cap is not None else DEFAULT_SPEED_CAP
        if back_cap > top + 1e-9:
            raise OverlayError("back cap %.2f above the speed cap %.2f (the jump-slot cap would clip it): raise --speed-cap"
                               % (back_cap, top))
    out_dir = hh.check_out_dir(out_dir, root)
    if os.path.exists(out_dir):
        raise OverlayError("%s already exists; refusing" % out_dir)
    if kind == "stock":
        r = build_stock(out_dir, speed_cap, heading_hold, liedown, lean_removed(lean, camera), back_cap, kick)
        verify_stock(r)
    else:
        raise OverlayError("unknown kind %r" % kind)
    hp = r["hh_policy"] or {}
    return {"kind": kind, "verified": True, "speed_cap": r["speed_cap"],
            "speed_cap_effective": r["speed_cap"] if r["speed_cap"] is not None else DEFAULT_SPEED_CAP,
            # walker max_vx_backward: the start's --back-cap, else the stock 0.3
            "back_cap": r["back_cap"], "back_cap_effective": r["back_cap"] if r["back_cap"] is not None else DEFAULT_BACK_CAP,
            "heading_hold": heading_hold, "liedown": r["liedown"], "launch": r["launch"], "config": r["config"],
            # --kick on: the leg-kick controller record (controller, init_s, fade_s, policy, sha256); else null
            "kick": r.get("kick"),
            # --lean: launch node-list entries not started; camera = the onboard camera node is launched
            **({"lean": lean, "not_launched": r["removed"], "camera": CAMERA_NODE not in r["removed"]}
               if kind == "stock" else {"lean": None, "not_launched": [], "camera": None}),
            **({"urdf": r["urdf"]} if "urdf" in r else {}),
            # heading-hold policy (status: heading_hold_overlay); null when the hold is on
            "policy": hp.get("policy"), "sha256": hp.get("sha256"), "hh_policy": hp.get("heading_hold")}


def main(argv=None):
    """CLI: build and verify one overlay. Prints its record as one JSON line (exit 0) or the refusal / error on
    stderr (exit 1); fcctl refuses the start on a non-zero exit or empty output."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("stock",))
    ap.add_argument("out_dir")
    ap.add_argument("--speed-cap", default=None)
    ap.add_argument("--back-cap", default=None)
    ap.add_argument("--heading-hold", default="on", choices=("on", "off"))
    ap.add_argument("--liedown", default="off", choices=("on", "off"))
    ap.add_argument("--lean", default="off", choices=("on", "off"))
    ap.add_argument("--camera", default="off", choices=("on", "off"))
    ap.add_argument("--kick", default="off", choices=("on", "off"))
    ap.add_argument("--root", default=os.environ.get("FC_ROOT") or hh.HOME + "/fc-v1")
    a = ap.parse_args(argv)
    try:
        r = build(a.kind, a.out_dir, a.root, a.speed_cap, a.heading_hold, a.liedown == "on", a.lean, a.camera,
                  a.back_cap, a.kick == "on")
    except OverlayError as e:
        print("stack_overlay: " + str(e.code), file=sys.stderr)
        return 1
    except (OSError, ValueError, KeyError, TypeError) as e:
        print("stack_overlay: %s: %s" % (type(e).__name__, e), file=sys.stderr)
        return 1
    print(json.dumps(r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
