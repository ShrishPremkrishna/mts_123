"""rosq.py — fcctl's ROS graph and controller queries (rclpy, no ros2 daemon). One compact JSON line.

  rosq.py probe [CMD_TOPIC]     velocity topology + controllers (fcctl status / ready / start)
  rosq.py controllers           controllers only
  rosq.py switch "<on...>" "<off...>" [strict]
                                SwitchController (BEST_EFFORT, or STRICT: all or nothing, used to hand the
                                legs from the walker to the lie-down controller), then re-list controllers
  rosq.py estop "<legs...>"     the stock R3 action (what drive_bridge.py does on a link E-STOP): publish
                                std_msgs/Empty on /emergency_stop while the manager is discovered, then
                                deactivate the active leg controllers (BEST_EFFORT), then re-list controllers

Service discovery budget (Dec 2 red, 02:39): every call is a fresh DDS participant and the controller manager's
services show up seconds later, longer right after a stack start or with the Pi loaded. The old 3 s
wait_for_service made `ready`'s software stand report "controller_manager not reachable" on a healthy homed
stack, then wait 180 s for a gamepad that is not on the floor. Now each service wait gets WAIT_S (default 10 s,
FC_ROSQ_WAIT_S; only the first one in a call really waits) and the answer ANSWER_S; errors say the budget.

Why the probe waits for the graph to settle (2026-11-23, mts): every call is a NEW DDS participant, and
discovery of a stack-sized graph (ros2_control_node alone has hundreds of endpoints) arrives in random order
over seconds. The old fixed 1.5 s spin missed cmd_vel_mux entirely in 3 of 12 probes on a stack-like graph
with the Pi loaded (domain 42 repro) and made `ready`'s verify step report "/cmd_vel publishers []" with
the mux running. Now: spin at least MIN_S, finish once the topology is complete and unchanged for QUIET_S,
give up at MAX_S and say why (mux process running but not discovered vs no mux process).

Host-wide DDS participants: under ROS_LOCALHOST_ONLY=1 rmw_fastrtps (Jazzy) announces only to the first 32
participant ids on 127.0.0.1 (udp maxInitialPeersRange = 32), and Fast DDS 2.14 allocates ids host-wide
across domains (one UDP port 7000+id each). Two participants with ids >= 32 never discover each other, so
the probe reports the count and warns near the limit.

Called only by fcctl.sh (its rosq function: `timeout 30`, ROS environment from the profile). probe and controllers
only read. switch and estop change which controllers drive the legs: switch can stand the robot up (walker on) or
drop it (legs off); estop only turns legs off. This file has no gate of its own (no --confirm, latch or tilt
check): those are fcctl.sh's, before it calls here. Exit code 0 whenever a JSON line was printed, also for
"ok":false; 2 = usage. A run killed by the outer timeout prints nothing.
"""
import json
import os
import sys
import time

MIN_S, QUIET_S, MAX_S = 2.0, 1.5, 8.0


def env_seconds(name, default, environ=os.environ):
    """A positive seconds setting from the environment (0.5..60), else the default."""
    try:
        v = float(environ.get(name, default))
    except ValueError:
        return default
    return v if 0.5 <= v <= 60 else default


WAIT_S = env_seconds("FC_ROSQ_WAIT_S", 10.0)   # service discovery (wait_for_service) per call
ANSWER_S = 5.0                                 # a discovered service's answer
# Every wait in one rosq run ends by TOTAL_S after rclpy is up, so the run finishes (with its own JSON and
# reason) before fcctl's outer `timeout 30` kills it (a killed rosq prints nothing). Python + rclpy start ~1-3 s.
TOTAL_S = 22.0


def budget(want, t0, now, total=TOTAL_S, floor=0.2):
    """Seconds a wait may take: want, cut to what is left of total since t0 (at least floor)."""
    return max(floor, min(want, total - (now - t0)))
MAX_INITIAL_PEERS = 32          # rmw_fastrtps_shared_cpp participant.cpp (jazzy), LOCALHOST range
MUX_NODE, BRIDGE_NODE = "cmd_vel_mux", "fc_drive_bridge"


# ---------------------------------------------------------------- pure helpers (tests/test_rosq.py)
def dds_participant_ids(proc_net_udp):
    """Participant ids from /proc/net/udp text: Fast DDS binds UDP 7000+id per participant (host-wide)."""
    ids = set()
    for line in proc_net_udp.splitlines()[1:]:
        f = line.split()
        if len(f) < 4 or ":" not in f[1]:
            continue
        try:
            port = int(f[1].rsplit(":", 1)[1], 16)
        except ValueError:
            continue
        if 7000 <= port < 7000 + 250:
            ids.add(port - 7000)
    return sorted(ids)


def dds_summary(ids):
    """{"participants", "max_id", "warn"}: warn is set once the highest id is within 4 of the discovery limit."""
    out = {"participants": len(ids), "max_id": max(ids) if ids else None, "warn": None}
    if ids and max(ids) >= MAX_INITIAL_PEERS - 4:
        out["warn"] = ("DDS participant id %d (limit %d for localhost discovery): too many ROS processes; "
                       "late ones may not discover each other" % (max(ids), MAX_INITIAL_PEERS))
    return out


def topology(cv, cs, cp, tp, topic):
    """Problems with the velocity chain from publisher/subscriber node-name lists (sorted)."""
    problems = []
    if cv != [MUX_NODE]:
        problems.append("/cmd_vel publishers %s (want exactly %s)" % (cv, MUX_NODE))
    if MUX_NODE not in cs:
        problems.append("%s not subscribed to %s" % (MUX_NODE, topic))
    if [n for n in cp if n != BRIDGE_NODE]:
        problems.append("%s publishers %s (want only %s)" % (topic, cp, BRIDGE_NODE))
    if len(tp) > 1:
        problems.append("/teleop_cmd_vel publishers %s (want at most one)" % tp)
    return problems


def complete(cv, cs):
    """The part of the topology that must be discovered before the probe may stop early."""
    return MUX_NODE in cv and MUX_NODE in cs


class Settle:
    """Stop when complete and unchanged for quiet_s (after min_s), or at max_s."""

    def __init__(self, min_s=MIN_S, quiet_s=QUIET_S, max_s=MAX_S):
        self.min_s, self.quiet_s, self.max_s = min_s, quiet_s, max_s
        self.snap, self.since = None, 0.0

    def update(self, t, snap, is_complete):
        """Feed the graph snapshot seen t seconds into the probe; True = stop spinning now."""
        if snap != self.snap:
            self.snap, self.since = snap, t
        if t >= self.max_s:
            return True
        return t >= self.min_s and is_complete and t - self.since >= self.quiet_s


def missing_mux_reason(cv, mux_running, waited):
    """Why the mux is not among the /cmd_vel publishers (None if it is). mux_running: True / False / None
    (unknown, treated as running): no process at all versus a process this participant has not discovered."""
    if MUX_NODE in cv:
        return None
    if mux_running is False:
        return "no cmd_vel_mux process running"
    return ("cmd_vel_mux process running but not discovered after %.1f s (DDS discovery incomplete: "
            "retry; if it persists see fcctl.sh status dds)" % waited)


def mux_process_running(proc="/proc"):
    """True if some process's argv[0] is named cmd_vel_mux_node, False if none, None if /proc cannot be listed."""
    try:
        pids = [p for p in os.listdir(proc) if p.isdigit()]
    except OSError:
        return None
    for p in pids:
        try:
            with open(os.path.join(proc, p, "cmdline"), "rb") as f:
                argv0 = f.read().split(b"\0", 1)[0]
        except OSError:
            continue
        if os.path.basename(argv0) == b"cmd_vel_mux_node":
            return True
    return False


def read_dds():
    """dds_summary for this host from /proc/net/udp, or None if it cannot be read."""
    try:
        with open("/proc/net/udp") as f:
            return dds_summary(dds_participant_ids(f.read()))
    except OSError:
        return None


# ---------------------------------------------------------------- rclpy
def main(argv):
    """Run one command (module docstring) as node fcctl_query, print one JSON line, return the exit code.
    Every service wait is cut by budget() so the whole run ends within TOTAL_S of rclpy coming up."""
    import rclpy
    from controller_manager_msgs.srv import ListControllers, SwitchController
    rclpy.init()
    node = rclpy.create_node("fcctl_query")

    t_up = time.monotonic()

    def call(srv, name, req):
        """One service call: the response, or None if the service was not discovered or did not answer in time."""
        cli = node.create_client(srv, name)
        if not cli.wait_for_service(timeout_sec=budget(WAIT_S, t_up, time.monotonic())):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=budget(ANSWER_S, t_up, time.monotonic()))
        return fut.result()

    unreachable = "controller_manager not reachable (no answer within %.0f s)" % WAIT_S

    def controllers():
        """{controller name: state} from a fresh list_controllers call, or None without an answer."""
        res = call(ListControllers, "/controller_manager/list_controllers", ListControllers.Request())
        return None if res is None else {c.name: c.state for c in res.controller}

    out = {}
    cmd = argv[0] if argv else "probe"
    if cmd == "probe":
        topic = argv[1] if len(argv) > 1 else "/llm_cmd_vel"

        def names(infos):
            return sorted(i.node_name for i in infos)

        settle, t0 = Settle(), time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            nodes = sorted({n for n, _ in node.get_node_names_and_namespaces()} - {"fcctl_query"})
            cv = names(node.get_publishers_info_by_topic("/cmd_vel"))
            cs = names(node.get_subscriptions_info_by_topic(topic))
            cp = names(node.get_publishers_info_by_topic(topic))
            tp = names(node.get_publishers_info_by_topic("/teleop_cmd_vel"))
            waited = time.monotonic() - t0
            if settle.update(waited, (tuple(nodes), tuple(cv), tuple(cs), tuple(cp), tuple(tp)), complete(cv, cs)):
                break
        out["nodes"] = nodes
        problems = topology(cv, cs, cp, tp, topic)
        dds = read_dds()
        why = missing_mux_reason(cv, mux_process_running() if MUX_NODE not in cv else True, waited)
        if why:
            problems.insert(0, why + (("; " + dds["warn"]) if dds and dds.get("warn") else ""))
        out["mux"] = {"ok": not problems, "alive": MUX_NODE in cv, "problems": problems,
                      "cmd_vel_pubs": cv, "topic": topic, "topic_subs": cs, "topic_pubs": cp, "teleop_pubs": tp}
        out["discovery"] = {"waited_s": round(waited, 1), "settled": complete(cv, cs) and waited < settle.max_s,
                            "nodes": len(nodes)}
        out["dds"] = dds
        out["controllers"] = controllers()
    elif cmd == "controllers":
        out["controllers"] = controllers()
        out["ok"] = out["controllers"] is not None
    elif cmd == "switch":
        # Only the difference is requested: activate what is not active, deactivate what is active and not wanted
        # on. Nothing to do = ok without a service call. "ok" is the manager's answer to the request; the fresh
        # list in "controllers" (None if that call got no answer) is what the caller confirms the result from.
        want_on = argv[1].split() if len(argv) > 1 else []
        want_off = argv[2].split() if len(argv) > 2 else []
        states = controllers()
        if states is None:
            out = {"ok": False, "error": unreachable}
        else:
            req = SwitchController.Request()
            req.activate_controllers = [c for c in want_on if states.get(c) != "active"]
            req.deactivate_controllers = [c for c in want_off if states.get(c) == "active" and c not in want_on]
            strict = len(argv) > 3 and argv[3] == "strict"
            req.strictness = SwitchController.Request.STRICT if strict else SwitchController.Request.BEST_EFFORT
            if not req.activate_controllers and not req.deactivate_controllers:
                out = {"ok": True, "changed": False}
            else:
                res = call(SwitchController, "/controller_manager/switch_controller", req)
                out = {"ok": bool(res and res.ok), "activate": list(req.activate_controllers),
                       "deactivate": list(req.deactivate_controllers),
                       "error": None if res else "no answer (gateway latched or manager busy)"}
                if res is not None and not res.ok:
                    out["error"] = "switch_controller answered ok=false"
            out["controllers"] = controllers()
    elif cmd == "estop":
        from std_msgs.msg import Empty
        legs = argv[1].split() if len(argv) > 1 else []
        pub = node.create_publisher(Empty, "/emergency_stop", 10)
        lst = node.create_client(ListControllers, "/controller_manager/list_controllers")
        t0, sent = time.monotonic(), 0
        # /emergency_stop every 0.1 s while the manager is discovered: an active neural controller matched in that
        # window zeroes kp at once (kd = estop_kd). The deactivation below is the part that always counts.
        while time.monotonic() - t0 < WAIT_S:
            pub.publish(Empty())
            sent += 1
            if lst.service_is_ready() and time.monotonic() - t0 >= 0.3:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        pub.publish(Empty())
        sent += 1
        states = controllers()
        out = {"emergency_stop": {"published": sent, "subscribers": pub.get_subscription_count()},
               "waited_s": round(time.monotonic() - t0, 1)}
        # No list = nothing deactivated: only the /emergency_stop messages above went out, with no confirmation
        # that any controller received them ("subscribers" is the matched count at that moment).
        if states is None:
            out.update(ok=False, error=unreachable, controllers=None)
        else:
            off = [c for c in legs if states.get(c) == "active"]
            out.update(ok=True, deactivate=off, error=None)
            if off:
                req = SwitchController.Request()
                req.deactivate_controllers = off
                req.strictness = SwitchController.Request.BEST_EFFORT
                res = call(SwitchController, "/controller_manager/switch_controller", req)
                out["ok"] = bool(res and res.ok)
                if res is None:
                    out["error"] = "no answer (gateway latched or manager busy)"
                elif not res.ok:
                    out["error"] = "switch_controller answered ok=false"
            out["controllers"] = controllers()
    else:
        print("usage: rosq.py probe [TOPIC] | controllers | switch '<on...>' '<off...>' [strict] | estop '<legs...>'",
              file=sys.stderr)
        return 2
    print(json.dumps(out, separators=(",", ":")))   # compact: fcctl.sh matches '"ok":true'
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
