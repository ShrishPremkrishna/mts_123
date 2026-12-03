"""stack_overlay.py: the per-start overlay (speed cap, back cap, heading hold, gentle lie-down controller).

Pure: fake stock trees shaped like the Pi's installed files. No ROS.
"""
import json
import os
import subprocess
import sys

import pytest

yaml = pytest.importorskip("yaml")
ROBOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROBOT)
import stack_overlay as so  # noqa: E402

hh = so.hh
LIM_LO = [-1.22, -0.42, -2.79, -2.51, -3.14, -0.71] * 2
LIM_HI = [2.51, 3.14, 0.71, 1.22, 0.42, 2.79] * 2
STANCE = [0.26, 0.0, -0.52, -0.26, 0.0, 0.52] * 2
DEFAULT_POLICY = json.dumps({"kp": 5.5, "kd": 0.25, "default_joint_pos": STANCE, "joint_lower_limits": LIM_LO,
                             "joint_upper_limits": LIM_HI, "gait_reference": {"period": 0.5}, "jump_slot": {},
                             "heading_hold": {"kp": 1.5, "clip": 1.0, "yaw_threshold": 0.1, "walk_threshold": 0.05},
                             "layers": [[0.5, -0.25]]}, indent=1)
LEGACY_POLICY = json.dumps({"use_imu": True, "kp": 5.0, "kd": 0.25, "default_joint_pos": STANCE,
                            "joint_lower_limits": LIM_LO, "joint_upper_limits": LIM_HI, "layers": [[1.0, 2.0]]})
WALKER_PARAMS = '''    repeat_action: 10
    gain_multiplier: 1.0
    estop_kd: 0.1
    joint_names: [a, b]
    init_kps: [7.5, 7.5]
    init_kds: [0.25, 0.25]
    init_duration: 2.0
    fade_in_duration: 2.0
    max_body_angle: 1.0
'''
STOCK_CONFIG = '''controller_manager:
  ros__parameters:
    update_rate: 520


    neural_controller_default:
      type: neural_controller/NeuralController


neural_controller:
  ros__parameters:
    model_path: "$(find-pkg-share neural_controller)/launch/legacy_walk_policy.json"


neural_controller_default:
  ros__parameters:
''' + WALKER_PARAMS + '''    game_buttons: false
    max_vx_forward: 0.49
    max_vx_backward: 0.3


    model_path: "$(find-pkg-share neural_controller)/launch/default_policy.json"


    chord_partner: "neural_controller_default_alt"


neural_controller_default_alt:
  ros__parameters:
''' + WALKER_PARAMS + '''    model_path: "$(find-pkg-share neural_controller)/launch/default_policy.json"


neural_controller_student:
  ros__parameters:
''' + WALKER_PARAMS + '''    model_path: "$(find-pkg-share neural_controller)/launch/test_policy.json"


estop_controller:
  ros__parameters:
    switch_button_indices: [0, 1]
    controller_names:
      [
        "neural_controller_default",
        "neural_controller",
        "neural_controller_student",
      ]
'''
STOCK_LAUNCH = '''from launch_ros.parameter_descriptions import ParameterFile
def generate_launch_description():
    robot_controllers = ParameterFile(
        PathJoinSubstitution(
            [FindPackageShare("neural_controller"), "launch", "config.yaml"]
        ),
        allow_substs=True,
    )
    default_alt_robot_controller_spawner = Node(package="controller_manager")
    nodes = [
        control_node,
        default_alt_robot_controller_spawner,
        joint_state_broadcaster_spawner,
        foxglove_bridge,
        joy_util_node,
        joy_node,
        camera_node,
    ]
    return LaunchDescription(nodes)
'''


@pytest.fixture
def stock(tmp_path, monkeypatch):
    src, inst = tmp_path / "src", tmp_path / "install"
    for d in (src, inst):
        d.mkdir()
        (d / "launch.py").write_text(STOCK_LAUNCH)
        (d / "config.yaml").write_text(STOCK_CONFIG)
        (d / "default_policy.json").write_text(DEFAULT_POLICY)
        (d / "legacy_walk_policy.json").write_text(LEGACY_POLICY)
    monkeypatch.setattr(hh, "STOCK_NC", str(src))
    monkeypatch.setattr(hh, "STOCK_INSTALLED", str(inst))
    root = tmp_path / "fc-v1"
    root.mkdir()
    return root


def out(root, name="r1"):
    return str(root / "runs" / name / "overlay")


def test_stock_all_options(stock):
    r = so.build("stock", out(stock), str(stock), speed_cap="0.8", heading_hold="off", liedown=True)
    assert r["verified"] and r["speed_cap"] == 0.8 == r["speed_cap_effective"] and r["heading_hold"] == "off"
    cfg = yaml.safe_load(open(r["config"]))
    src = yaml.safe_load(STOCK_CONFIG)
    for w in so.STOCK_WALKERS:
        p = cfg[w]["ros__parameters"]
        assert p["max_vx_forward"] == 0.8 and p["speed_cap"] == 0.8 and p["model_path"] == r["policy"]
    assert cfg["neural_controller_default"]["ros__parameters"]["max_vx_backward"] == 0.3     # unchanged
    assert cfg["neural_controller"] == src["neural_controller"]
    # R3 (stock estop_controller) now also deactivates the lie-down controller; buttons keep their names
    ep, sp = cfg["estop_controller"]["ros__parameters"], src["estop_controller"]["ros__parameters"]
    assert ep["controller_names"] == sp["controller_names"] + [so.LIEDOWN] and r["liedown"]["r3_deactivates"]
    assert ep["switch_button_indices"] == sp["switch_button_indices"]
    # lie-down instance: walker params + pose/policy/timing, never other gains
    assert cfg["controller_manager"]["ros__parameters"][so.LIEDOWN] == {"type": so.NEURAL_TYPE}
    lp = cfg[so.LIEDOWN]["ros__parameters"]
    assert lp["default_joint_pos"] == so.LIE_POSE and lp["init_duration"] == so.LIEDOWN_INIT_S
    assert lp["init_kps"] == [7.5, 7.5] and lp["init_kds"] == [0.25, 0.25] and "chord_partner" not in lp
    assert lp["model_path"] == r["liedown"]["policy"]
    pol, legacy = json.load(open(lp["model_path"])), json.loads(LEGACY_POLICY)
    assert pol.pop("default_joint_pos") == so.LIE_POSE and legacy.pop("default_joint_pos") and pol == legacy
    launch = open(r["launch"]).read()
    assert so.LIEDOWN in launch and "        fc_liedown_spawner,\n" in launch and json.dumps(r["config"]) in launch
    assert "FindPackageShare(\"neural_controller\"), \"launch\", \"config.yaml\"" not in launch
    compile(launch, "launch", "exec")


def test_stock_lean_drops_viewer_and_camera_only(stock):
    r = so.build("stock", out(stock), str(stock), liedown=True, lean="on")
    assert r["lean"] == "on" and r["not_launched"] == ["foxglove_bridge", "camera_node"] and r["camera"] is False
    launch = open(r["launch"]).read()
    listed = so._node_list(launch)
    assert {"foxglove_bridge", "camera_node"}.isdisjoint(listed)
    assert {"control_node", "joint_state_broadcaster_spawner", "joy_node", "joy_util_node",
            "default_alt_robot_controller_spawner", "fc_liedown_spawner"} <= listed
    # only the two list lines differ from the liedown-only overlay
    base = so.build("stock", out(stock, "r2"), str(stock), liedown=True)
    a, b = open(base["launch"]).read().splitlines(), launch.splitlines()
    diff = [(x, y) for x, y in zip(a, b) if x.replace(base["config"], r["config"]) != y]
    assert len(a) == len(b) and [y.split("#")[1].split(",")[0].strip() for _, y in diff] == ["foxglove_bridge", "camera_node"]
    assert base["lean"] == "off" and base["not_launched"] == [] and base["camera"] is True
    # the config is untouched by lean
    od = lambda rec: os.path.dirname(rec["config"])
    assert open(r["config"]).read().replace(od(r), "D") == open(base["config"]).read().replace(od(base), "D")


def test_stock_lean_camera_on_keeps_camera(stock):
    r = so.build("stock", out(stock), str(stock), lean="on", camera="on")
    assert r["not_launched"] == ["foxglove_bridge"] and r["camera"] is True
    listed = so._node_list(open(r["launch"]).read())
    assert "camera_node" in listed and "foxglove_bridge" not in listed


def test_lean_refused_on_changed_layout(stock, tmp_path):
    for d in ("src", "install"):
        p = tmp_path / d / "launch.py"
        p.write_text(STOCK_LAUNCH.replace("        camera_node,\n", ""))
    with pytest.raises(so.OverlayError, match="camera_node"):
        so.build("stock", out(stock), str(stock), lean="on")
    so.build("stock", out(stock, "r2"), str(stock), lean="on", camera="on")     # camera kept: no edit needed


def test_lean_verify_catches_relisted_node(stock):
    r = so.build("stock", out(stock), str(stock), lean="on")
    rec = so.build_stock(out(stock, "r3"), removed=["foxglove_bridge", "camera_node"])
    text = open(rec["launch"]).read()
    open(rec["launch"], "w").write(text.replace("        # camera_node," + so.LEAN_MARK, "        camera_node,"))
    with pytest.raises(so.OverlayError):
        so.verify_stock(rec)
    assert so.verify_stock({**rec, "launch": r["launch"], "config": r["config"]})


def test_lie_pose_is_mirrored_and_inside_driver_limits():
    lim = json.load(open(os.path.join(ROBOT, "..", "..", "..", "foundation", "configs", "class-driver-joint-limits.json"))) \
        if os.path.exists(os.path.join(ROBOT, "..", "..", "..", "foundation", "configs", "class-driver-joint-limits.json")) else None
    assert so.LIE_POSE[:3] == [-v for v in so.LIE_POSE[3:6]] and so.LIE_POSE[:6] == so.LIE_POSE[6:]
    if lim:
        for name, q in zip(so.JOINT_NAMES, so.LIE_POSE):
            lo, hi = lim["joint_limits"][name]
            assert lo < q < hi, (name, q)


def test_r3_list_untouched_without_liedown_and_refused_when_odd(stock, tmp_path):
    r = so.build("stock", out(stock), str(stock), speed_cap=0.6)
    assert yaml.safe_load(open(r["config"]))["estop_controller"] == yaml.safe_load(STOCK_CONFIG)["estop_controller"]
    assert so.add_estop_name('estop_controller:\n  ros__parameters:\n    controller_names: ["a"]\n', "b").endswith(
        'controller_names: ["a", "b"]\n')
    for bad in ('estop_controller:\n  ros__parameters:\n    controller_names: ["a", "b"]\n',      # already listed
                'estop_controller:\n  ros__parameters:\n    controller_names:\n      - a\n',         # block list
                'other:\n  ros__parameters:\n    x: 1\n'):                                        # no section
        with pytest.raises(so.OverlayError):
            so.add_estop_name(bad, "b")
    # a config with more switch buttons than names before ours would let a button select the lie-down: refused
    for d in ("src", "install"):
        p = tmp_path / d / "config.yaml"
        p.write_text(STOCK_CONFIG.replace("switch_button_indices: [0, 1]", "switch_button_indices: [0, 1, 2, 3]"))
    with pytest.raises(so.OverlayError, match="R3 list"):
        so.build("stock", out(stock, "r9"), str(stock), liedown=True)


def test_stock_speed_cap_only_touches_caps(stock):
    r = so.build("stock", out(stock), str(stock), speed_cap=0.3)
    cfg, src = yaml.safe_load(open(r["config"])), yaml.safe_load(STOCK_CONFIG)
    for w in so.STOCK_WALKERS:
        src[w]["ros__parameters"].update(max_vx_forward=0.3, speed_cap=0.3)
    assert cfg == src and r["liedown"] is None and r["policy"] is None


def test_stock_back_cap_only_touches_max_vx_backward(stock):
    r = so.build("stock", out(stock), str(stock), speed_cap=1.5, back_cap="0.45")
    assert r["back_cap"] == 0.45 == r["back_cap_effective"] and r["speed_cap"] == 1.5
    cfg, src = yaml.safe_load(open(r["config"])), yaml.safe_load(STOCK_CONFIG)
    for w in so.STOCK_WALKERS:      # _default_alt has no max_vx_backward in the source: inserted, like max_vx_forward
        src[w]["ros__parameters"].update(max_vx_forward=1.5, speed_cap=1.5, max_vx_backward=0.45)
    assert cfg == src
    raw = {"speed_cap": 1.5, "back_cap": 0.45, "heading_hold": "on", "hh_policy": None, "launch": r["launch"],
           "config": r["config"], "liedown": None}
    assert so.verify_stock(raw)
    with pytest.raises(so.OverlayError):    # a record claiming another value fails verification
        so.verify_stock({**raw, "back_cap": 0.4})


def test_back_cap_absent_is_today(stock):
    r = so.build("stock", out(stock), str(stock), speed_cap=1.5)
    assert r["back_cap"] is None and r["back_cap_effective"] == so.DEFAULT_BACK_CAP == 0.3
    assert yaml.safe_load(open(r["config"]))["neural_controller_default"]["ros__parameters"]["max_vx_backward"] == 0.3
    assert "max_vx_backward" not in yaml.safe_load(open(r["config"]))["neural_controller_default_alt"]["ros__parameters"]


@pytest.mark.parametrize("cap", ["0.29", "0.61", "1.5", "abc", "nan"])
def test_back_cap_range_refused(stock, cap):
    with pytest.raises(so.OverlayError):
        so.build("stock", out(stock), str(stock), speed_cap=1.5, back_cap=cap)
    assert not os.path.exists(out(stock))


def test_back_cap_above_speed_cap_refused(stock):
    with pytest.raises(so.OverlayError, match="speed cap 0.49"):     # no --speed-cap: the stock 0.49 walk cap
        so.build("stock", out(stock), str(stock), back_cap=0.55)
    with pytest.raises(so.OverlayError, match="speed cap 0.40"):
        so.build("stock", out(stock, "b"), str(stock), speed_cap=0.4, back_cap=0.45)
    assert so.build("stock", out(stock, "c"), str(stock), back_cap=0.45)["verified"]


@pytest.mark.parametrize("cap", ["0.29", "1.51", "abc", "-0.5", "nan"])
def test_speed_cap_range_refused(stock, cap):
    with pytest.raises(so.OverlayError):
        so.build("stock", out(stock), str(stock), speed_cap=cap)
    assert not os.path.exists(out(stock))


def test_liedown_refuses_wider_gains_or_pose_outside_limits(stock, tmp_path):
    for d in ("src", "install"):
        p = json.loads(LEGACY_POLICY)
        p["kp"] = 6.0
        (tmp_path / d / "legacy_walk_policy.json").write_text(json.dumps(p))
    with pytest.raises(so.OverlayError, match="gains"):
        so.build("stock", out(stock, "a"), str(stock), liedown=True)
    for d in ("src", "install"):
        p = json.loads(LEGACY_POLICY)
        p["joint_upper_limits"] = [0.1] * 12
        (tmp_path / d / "legacy_walk_policy.json").write_text(json.dumps(p))
    with pytest.raises(so.OverlayError, match="outside the policy limits"):
        so.build("stock", out(stock, "b"), str(stock), liedown=True)
    for d in ("src", "install"):
        p = json.loads(LEGACY_POLICY)
        p["gait_reference"] = {}
        (tmp_path / d / "legacy_walk_policy.json").write_text(json.dumps(p))
    with pytest.raises(so.OverlayError, match="gait"):
        so.build("stock", out(stock, "c"), str(stock), liedown=True)


def test_liedown_refuses_changed_launch_layout(stock, tmp_path):
    for d in ("src", "install"):
        (tmp_path / d / "launch.py").write_text(STOCK_LAUNCH.replace("    nodes = [\n", "    nodes = [  # edited\n"))
    with pytest.raises(so.OverlayError, match="node list"):
        so.build("stock", out(stock), str(stock), liedown=True)


def test_verify_catches_tampering(stock):
    r = so.build("stock", out(stock), str(stock), speed_cap=0.8, liedown=True)
    raw = {"speed_cap": 0.8, "heading_hold": "on", "hh_policy": None, "launch": r["launch"], "config": r["config"],
           "liedown": r["liedown"]}
    assert so.verify_stock(raw)
    text = open(r["config"]).read()
    open(r["config"], "w").write(text.replace("init_duration: 2.5", "init_duration: 0.5"))
    with pytest.raises(so.OverlayError):
        so.verify_stock(raw)
    open(r["config"], "w").write(text.replace("init_kps: [7.5, 7.5]\n    kp_scale", "init_kps: [9.5, 9.5]\n    kp_scale")
                                 if "kp_scale" in text else text.replace("init_kps: [7.5, 7.5]", "init_kps: [9.5, 9.5]"))
    with pytest.raises(so.OverlayError):
        so.verify_stock(raw)


def test_stock_refuses_src_install_mismatch(stock, tmp_path):
    (tmp_path / "install" / "legacy_walk_policy.json").write_text(LEGACY_POLICY + " ")
    with pytest.raises(so.OverlayError, match="differ"):
        so.build("stock", out(stock), str(stock), liedown=True)
    assert so.build("stock", out(stock, "r2"), str(stock), speed_cap=0.5)["verified"]   # not needed without lie-down


def test_refuses_existing_or_outside_dir(stock, tmp_path):
    so.build("stock", out(stock), str(stock), speed_cap=0.8)
    with pytest.raises(so.OverlayError, match="exists"):
        so.build("stock", out(stock), str(stock), speed_cap=0.8)
    with pytest.raises(hh.OverlayError):
        so.build("stock", str(tmp_path / "elsewhere"), str(stock), speed_cap=0.8)


def test_cli_fails_loudly(tmp_path):
    root = tmp_path / "fc-v1"
    root.mkdir()
    env = {**os.environ, "HOME": str(tmp_path)}
    for args in (["stock", str(root / "a"), "--speed-cap", "0.8"], ["stock", str(root / "b"), "--speed-cap", "2"],
                 ["stock", str(root / "c"), "--liedown", "on"], ["stock", str(root / "d"), "--back-cap", "0.7"]):
        p = subprocess.run([sys.executable, os.path.join(ROBOT, "stack_overlay.py"), *args, "--root", str(root)],
                           capture_output=True, text=True, env=env)
        assert p.returncode == 1 and p.stdout == "" and p.stderr.startswith("stack_overlay: "), p


# ---------------------------------------------------------------- --kick (leg-kick controller, free kick)

def fake_kick_policy(tmp_path, monkeypatch, **edit):
    """A small policy shaped like policies/leg_kick.json; the sha pin follows it (monkeypatched)."""
    p = {"kp": 5.5, "kd": 0.25, "default_joint_pos": STANCE, "joint_lower_limits": LIM_LO, "joint_upper_limits": LIM_HI,
         "trick": {"name": "leg_kick", "clips": [{"name": n} for n in so.KICK_CLIPS]}, "layers": [[1.0]]}
    p.update(edit)
    path = tmp_path / "kick_src.json"
    path.write_text(json.dumps(p))
    monkeypatch.setattr(so, "KICK_SRC_POLICY", str(path))
    monkeypatch.setattr(so, "KICK_POLICY_SHA", hh.sha256(str(path)))
    return path


def test_kick_off_by_default_changes_nothing(stock):
    a = so.build("stock", out(stock, "a"), str(stock), liedown=True)
    b = so.build("stock", out(stock, "b"), str(stock), liedown=True, kick=False)
    assert a["kick"] is None and b["kick"] is None
    cfg, src = yaml.safe_load(open(a["config"])), yaml.safe_load(STOCK_CONFIG)
    assert cfg[so.KICK] == src[so.KICK]                                  # the student slot keeps its course policy
    assert not os.path.exists(os.path.join(os.path.dirname(a["config"]), "kick_policy.json"))


@pytest.mark.parametrize("liedown", [True, False])
def test_stock_kick_on_with_the_real_policy(stock, liedown):
    """--kick on: the course student slot runs the pinned kick policy (Nov 16 robot kicks); nothing else changes."""
    r = so.build("stock", out(stock), str(stock), liedown=liedown, kick=True)
    k = r["kick"]
    assert r["verified"] and k["controller"] == so.KICK == "neural_controller_student"
    assert k["sha256"] == so.KICK_POLICY_SHA and k["r3_deactivates"]
    assert k["init_s"] == 2.0 and k["fade_s"] == 2.0                     # the slot's own course blend
    assert open(k["policy"], "rb").read() == open(so.KICK_SRC_POLICY, "rb").read()      # bytes unchanged
    assert os.path.dirname(k["policy"]) == os.path.dirname(r["config"])                 # run-dir copy
    cfg, src = yaml.safe_load(open(r["config"])), yaml.safe_load(STOCK_CONFIG)
    exp = dict(src[so.KICK]["ros__parameters"], model_path=k["policy"])
    assert cfg[so.KICK]["ros__parameters"] == exp                        # only model_path changed
    assert so.KICK not in cfg["controller_manager"]["ros__parameters"]   # no new controller
    names = cfg["estop_controller"]["ros__parameters"]["controller_names"]
    assert names == src["estop_controller"]["ros__parameters"]["controller_names"] + ([so.LIEDOWN] if liedown else [])
    launch = open(r["launch"]).read()
    assert "fc_kick_spawner" not in launch and launch.count('"--inactive"') == int(liedown)
    compile(launch, "launch", "exec")


def test_kick_refuses_a_policy_that_is_not_the_pinned_one(stock, tmp_path, monkeypatch):
    bad = tmp_path / "other.json"
    bad.write_text(open(so.KICK_SRC_POLICY).read() + " ")
    monkeypatch.setattr(so, "KICK_SRC_POLICY", str(bad))
    with pytest.raises(so.OverlayError, match="pinned"):
        so.build("stock", out(stock), str(stock), kick=True)
    assert not os.path.exists(os.path.join(out(stock), "config.yaml"))


@pytest.mark.parametrize("edit,match", [
    ({"kp": 6.0}, "gains"), ({"kd": 0.3}, "gains"),
    ({"joint_upper_limits": [v + 0.1 for v in LIM_HI]}, "wider"),
    ({"joint_lower_limits": [v - 0.1 for v in LIM_LO]}, "wider"),
    ({"default_joint_pos": [0.3] + STANCE[1:]}, "stance"),
    ({"trick": {"clips": [{"name": "stand_idle"}, {"name": "kick_right"}]}}, "clips"),
    ({"trick": {"clips": [{"name": n} for n in so.KICK_CLIPS + ("spin",)]}}, "clips"),
    ({"default_joint_pos": STANCE[:6]}, "12-joint")])
def test_kick_policy_checks(stock, tmp_path, monkeypatch, edit, match):
    fake_kick_policy(tmp_path, monkeypatch, **edit)
    with pytest.raises(so.OverlayError, match=match):
        so.build("stock", out(stock), str(stock), kick=True)


def test_kick_policy_float32_stance_and_limits_pass(stock, tmp_path, monkeypatch):
    # the real kick JSON stores float32 values: 3e-8 off the walker's, inside the 1e-6 tolerance
    fake_kick_policy(tmp_path, monkeypatch, default_joint_pos=[v + 3e-8 for v in STANCE],
                     joint_lower_limits=[v - 3e-8 for v in LIM_LO], joint_upper_limits=[v + 3e-8 for v in LIM_HI])
    assert so.build("stock", out(stock), str(stock), kick=True)["kick"]["controller"] == so.KICK


def test_kick_verify_catches_tampering(stock, tmp_path):
    r = so.build("stock", out(stock), str(stock), liedown=True, kick=True)
    raw = {"speed_cap": None, "heading_hold": "on", "hh_policy": None, "launch": r["launch"], "config": r["config"],
           "liedown": r["liedown"], "kick": r["kick"]}
    assert so.verify_stock(raw)
    text = open(r["config"]).read()
    open(r["config"], "w").write(text.replace(r["kick"]["policy"], r["kick"]["policy"] + ".x"))
    with pytest.raises(so.OverlayError):
        so.verify_stock(raw)
    open(r["config"], "w").write(text)
    open(r["kick"]["policy"], "a").write(" ")
    with pytest.raises(so.OverlayError, match="kick policy"):
        so.verify_stock(raw)
    with pytest.raises(so.OverlayError):                    # a record without the kick: config differs
        so.verify_stock({**raw, "kick": None})


def test_cli_kick_option(stock):
    env = {**os.environ}
    p = subprocess.run([sys.executable, os.path.join(ROBOT, "stack_overlay.py"), "stock", out(stock), "--kick", "maybe",
                        "--root", str(stock)], capture_output=True, text=True, env=env)
    assert p.returncode == 2 and "--kick" in p.stderr
