"""drive_bridge.py as a process, device-free: a stub ROS (just enough of rclpy and the message modules for main())
on PYTHONPATH, real UDP on localhost. Covers what the pure tests cannot: the startup order of the UDP thread
and what happens when it dies. Dec 2: 8e47eaf defined legs_off_now after thread.start(); the laptop was already
sending, the first ack raised NameError, the thread died silently and the process stayed up deaf ("READY RAN, NO
LINK"). The same checks against real rclpy: test_estop_ros.py (Docker)."""
import json
import os
import socket
import subprocess
import sys
import textwrap
import threading
import time

import pytest

ROBOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIDGE = os.path.join(ROBOT, "drive_bridge.py")
sys.path.insert(0, ROBOT)
import drive_bridge as db  # noqa: E402

KEY = bytes(range(32))

# rclpy.create_node sleeps like a real DDS participant does, so packets queue on the bound socket before the UDP
# thread starts: the floor's order of events.
STUB = {
    "rclpy/__init__.py": """
        import time
        _ok = [False]
        class _Logger:
            def warning(self, *a): pass
            info = error = warning
        class _Pub:
            def publish(self, msg): pass
        class _Client:
            def service_is_ready(self): return False
            def call_async(self, req): raise AssertionError("service never ready in the stub")
            def remove_pending_request(self, fut): pass
        class _Node:
            def create_publisher(self, *a, **k): return _Pub()
            def create_client(self, *a, **k): return _Client()
            def create_subscription(self, *a, **k): return object()
            def get_logger(self): return _Logger()
            def count_publishers(self, topic): return 0
            def count_subscribers(self, topic): return 0
            def destroy_publisher(self, pub): pass
            def destroy_node(self): pass
        def init(**kw): _ok[0] = True
        def create_node(name):
            time.sleep(0.3)
            return _Node()
        def ok(): return _ok[0]
        def spin_once(node, timeout_sec=None): time.sleep(timeout_sec or 0.005)
        def try_shutdown(): _ok[0] = False
    """,
    "rclpy/qos.py": "qos_profile_sensor_data = None\n",
    "rclpy/signals.py": "class SignalHandlerOptions:\n    NO = 0\n",
    "geometry_msgs/__init__.py": "",
    "geometry_msgs/msg.py": """
        class _V:
            x = y = z = 0.0
        class Twist:
            def __init__(self):
                self.linear, self.angular = _V(), _V()
    """,
    "std_msgs/__init__.py": "",
    "std_msgs/msg.py": "class Empty:\n    pass\n",
    "controller_manager_msgs/__init__.py": "",
    "controller_manager_msgs/srv.py": """
        class _Srv:
            class Request:
                STRICT, BEST_EFFORT = 2, 1
        class ListControllers(_Srv): pass
        class SwitchController(_Srv): pass
    """,
}


@pytest.fixture
def env(tmp_path):
    for rel, body in STUB.items():
        path = tmp_path / "stub" / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(textwrap.dedent(body))
    key = tmp_path / "link.key"
    key.write_text(KEY.hex())
    key.chmod(0o600)
    return tmp_path


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def bridge_args(tmp, port, state_file=""):
    return ["--robot-id", "blue", "--key-file", str(tmp / "link.key"), "--state-file", state_file, "--latch-file", "",
            "--port", str(port), "--bind", "127.0.0.1", "--no-mux-guard", "--imu-topic", ""]


def start(tmp, port, script=BRIDGE, wrapper=None, stdout=subprocess.PIPE, state_file=""):
    """wrapper: Python source run instead of the script (it gets the bridge argv as ARGV)."""
    e = {**os.environ, "PYTHONPATH": str(tmp / "stub")}
    args = bridge_args(tmp, port, state_file)
    if wrapper is None:
        cmd = [sys.executable, "-u", str(script), *args]
    else:
        cmd = [sys.executable, "-u", "-c", f"ARGV = {args!r}\nimport sys\nsys.path.insert(0, {ROBOT!r})\n{wrapper}"]
    return subprocess.Popen(cmd, env=e, stdout=stdout, stderr=subprocess.STDOUT, text=True)


class StalledLog:
    """The bridge's stdout/stderr as a pipe that is already full, drained only after `stall_s`. main()'s first
    print after thread.start() then blocks, so the UDP thread handles the queued packets before main() runs
    another line. That is the floor's interleaving (main slow, packets waiting), made deterministic: on a fast
    machine main() usually wins the race and the Dec 2 bug hides."""

    def __init__(self, stall_s):
        self.r, self.w = os.pipe()
        os.set_blocking(self.w, False)
        try:
            while True:
                os.write(self.w, b"x")
        except BlockingIOError:
            pass
        os.set_blocking(self.w, True)
        self.data = bytearray()
        self.thread = threading.Thread(target=self.drain, args=(stall_s,), daemon=True)
        self.thread.start()

    def drain(self, stall_s):
        time.sleep(stall_s)
        while True:
            chunk = os.read(self.r, 65536)
            if not chunk:
                return
            self.data += chunk

    def text(self):
        """After the process exited: what it printed (the filler stripped)."""
        self.thread.join(timeout=10)
        os.close(self.r)
        return self.data.decode(errors="replace").lstrip("x")


class Sender:
    """The laptop: signed packets at 30 Hz from before the bridge starts, counting verified acks."""

    def __init__(self, port):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", 0))
        self.s.settimeout(0.02)
        self.port, self.seq, self.acks, self.run = port, 0, 0, True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self):
        while self.run:
            self.seq += 1
            m = {"v": 2, "robot": "blue", "sid": "pre", "seq": self.seq, "t": time.time(), "vx": 0.0, "vy": 0.0,
                 "wz": 0.0, "ttl": 0.25}
            try:
                self.s.sendto(db.sign(KEY, m), ("127.0.0.1", self.port))
            except OSError:
                pass   # nothing bound yet (ICMP port unreachable)
            end = time.monotonic() + 1 / 30
            while time.monotonic() < end:
                try:
                    a = json.loads(self.s.recv(4096))
                    if db.verify(KEY, a):
                        self.acks += 1
                except (socket.timeout, OSError, ValueError):
                    pass

    def close(self):
        self.run = False
        self.thread.join(timeout=2)
        self.s.close()


def stop(p):
    if p.poll() is None:
        p.terminate()
    try:
        p.wait(timeout=10)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()


def acks_and_alive(tmp, script=BRIDGE):
    """Sender first, then the bridge (log stalled for 1 s); returns (acks, alive after 5 s, exit code, log)."""
    port = free_port()
    snd = Sender(port)
    log = StalledLog(1.0)
    try:
        time.sleep(0.3)                       # the laptop is already sending when Ready starts the bridge
        p = start(tmp, port, script, stdout=log.w)
        os.close(log.w)
        end = time.monotonic() + 5
        while time.monotonic() < end and snd.acks < 10 and p.poll() is None:
            time.sleep(0.05)
        time.sleep(0.5)
        alive = p.poll() is None
    finally:
        snd.close()
    stop(p)
    return snd.acks, alive, p.returncode, log.text()


def test_bridge_started_into_a_live_sender_acks_and_stays_up(env):
    acks, alive, rc, out = acks_and_alive(env)
    assert acks >= 10 and alive, out
    assert "FATAL" not in out and rc == 0, out                # SIGTERM: a clean exit


def test_the_dec2_ordering_now_exits_loudly_instead_of_going_deaf(env, tmp_path):
    """8e47eaf's order (legs_off_now defined after thread.start()), rebuilt from today's source: the test above
    catches it, and the watchdog turns the dead receiver into a nonzero exit with the cause in the log."""
    src = open(BRIDGE).read()
    marker, anchor = "    # Defined before the UDP thread starts", "    def on_lie_switch_done(fut):"
    if marker not in src or anchor not in src:
        pytest.skip("drive_bridge.py layout changed; rebuild this mutation")
    i = src.index(marker)
    j = src.index("\n\n", i) + 2
    block, src = src[i:j], src[:i] + src[j:]
    k = src.index(anchor)
    buggy = tmp_path / "drive_bridge_8e47eaf_order.py"
    buggy.write_text(src[:k] + block + src[k:])
    acks, alive, rc, out = acks_and_alive(env, buggy)
    assert acks == 0 and not alive, out
    assert rc == 1, out
    assert "[bridge] FATAL udp thread died: NameError" in out and "legs_off_now" in out, out
    assert "[bridge] FATAL udp receiver gone" in out


def test_exception_in_the_receive_path_exits_nonzero_with_the_traceback(env):
    port = free_port()
    p = start(env, port, wrapper=textwrap.dedent("""
        import drive_bridge as db
        def boom(*a, **k):
            raise RuntimeError("injected ack failure")
        db.BridgeCore.make_ack = boom
        sys.exit(db.main(ARGV))
    """))
    snd = Sender(port)
    try:
        out, _ = p.communicate(timeout=10)       # exits on its own: no terminate
    finally:
        snd.close()
        stop(p)
    assert p.returncode == 1, out
    assert "[bridge] FATAL udp thread died: RuntimeError('injected ack failure')" in out, out
    assert "Traceback (most recent call last)" in out and "in boom" in out
    assert "[bridge] FATAL udp receiver gone" in out and "[bridge] exit {" in out   # the normal shutdown ran


def test_a_slow_disk_never_stalls_the_main_loop_and_the_exit_save_is_last(env):
    """Dec 2 floor: the 1 Hz replay-state save (fsync on the SD card) ran on the main thread and stalled spin, the
    guards and the 50 Hz publish for 0.6-1.9 s. Here every write takes 1 s: the main loop's longest gap between
    spins stays short, the writes never overlap (same tmp file), and the last one is the synchronous save at exit
    with the newest state."""
    port, state = free_port(), env / "bridge_state.json"
    p = start(env, port, state_file=str(state), wrapper=textwrap.dedent("""
        import json, os, signal, threading, time
        import rclpy
        import drive_bridge as db
        real, busy, gap, n = db.save_replay_state, [], [None, 0.0], [0]
        marks = os.path.dirname(ARGV[ARGV.index("--state-file") + 1])
        def slow(path, state):
            who = threading.current_thread().name
            if busy:
                print("[test] OVERLAP", flush=True)
            busy.append(who)
            try:
                if who != "MainThread":
                    n[0] += 1
                    open(os.path.join(marks, "writing%d" % n[0]), "w").close()
                time.sleep(1.0)
                real(path, state)
                print("[test] wrote " + json.dumps({"by": who, "seq": state["last_seq"]}), flush=True)
            finally:
                busy.pop()
        spin = rclpy.spin_once
        def spin_once(node, timeout_sec=None):
            now = time.monotonic()
            if gap[0] is not None:
                gap[1] = max(gap[1], now - gap[0])
            gap[0] = now
            spin(node, timeout_sec=timeout_sec)
        db.save_replay_state, rclpy.spin_once = slow, spin_once
        signal.signal(signal.SIGTERM, db._sigterm)
        rc = db.main(ARGV)
        print("[test] worst_gap %.3f" % gap[1], flush=True)
        sys.exit(rc)
    """))
    snd = Sender(port)
    try:
        end = time.monotonic() + 20
        while time.monotonic() < end and p.poll() is None and not (env / "writing3").exists():
            time.sleep(0.01)
        assert (env / "writing3").exists() and p.poll() is None
        p.terminate()                  # during the writer's third write: the exit save must wait for it
        out, _ = p.communicate(timeout=15)
    finally:
        snd.close()
        stop(p)
    assert p.returncode == 0 and "OVERLAP" not in out and "save failed" not in out, out
    wrote = [json.loads(l.split("wrote ", 1)[1]) for l in out.splitlines() if l.startswith("[test] wrote ")]
    who, seqs = [w["by"] for w in wrote], [w["seq"] for w in wrote]
    assert who[0] == "MainThread" and who[-1] == "MainThread" and set(who[1:-1]) == {"state-saver"}, out
    assert len(wrote) == 5 and seqs == sorted(seqs) and seqs[-1] > seqs[-2] > 0, out   # startup, 3 periodic, exit
    assert db.load_replay_state(str(state))["last_seq"] == seqs[-1]                    # the exit save is on the disk
    assert [f for f in os.listdir(env) if f.startswith("bridge_state")] == ["bridge_state.json"]
    gap = float(out.split("[test] worst_gap ", 1)[1].split()[0])
    assert gap < 0.5, out                                      # the old in-loop save: >= 1.0
