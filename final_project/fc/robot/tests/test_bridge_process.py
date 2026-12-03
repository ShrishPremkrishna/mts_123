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


def bridge_args(tmp, port):
    return ["--robot-id", "blue", "--key-file", str(tmp / "link.key"), "--state-file", "", "--latch-file", "",
            "--port", str(port), "--bind", "127.0.0.1", "--no-mux-guard", "--imu-topic", ""]


def start(tmp, port, script=BRIDGE, wrapper=None, stdout=subprocess.PIPE):
    """wrapper: Python source run instead of the script (it gets the bridge argv as ARGV)."""
    e = {**os.environ, "PYTHONPATH": str(tmp / "stub")}
    args = bridge_args(tmp, port)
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
