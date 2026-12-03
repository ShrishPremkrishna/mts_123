"""Link: signed packet format, ttl, hard ceilings, ack auth against a local UDP bridge."""
import json
import math
import socket
import threading
import time

import pytest

from fc.core import Cmd, RobotCfg
from fc.link import CEIL, RESOLVE_RETRY_S, Link, clamp_cmd, kick_field, packet
from fc.robot import drive_bridge as db
from fc.robot.keygen import write_key

KEY = bytes(range(32))


@pytest.fixture
def key_file(tmp_path):
    path = tmp_path / "link.key"
    path.write_text(KEY.hex() + "\n")
    path.chmod(0o600)
    return path


def test_packet_format_and_ttl():
    raw = packet(KEY, "blue", "abc", 7, Cmd(0.1, -0.05, 0.3), {"max_vx": 0.3, "max_vy": 0.15, "max_wz": 1.0, "ttl_s": 0.4}, t=12.5)
    msg = json.loads(raw)
    mac = msg.pop("mac")
    assert msg == {"v": 2, "robot": "blue", "sid": "abc", "seq": 7, "t": 12.5, "vx": 0.1, "vy": -0.05, "wz": 0.3, "ttl": 0.4}
    assert db.verify(KEY, {**msg, "mac": mac})
    assert db.parse_packet(raw, KEY).seq == 7                               # the bridge accepts it as-is
    assert json.loads(packet(KEY, "b", "s", 1, Cmd(), {"ttl_s": 99}))["ttl"] == 0.5      # ttl clamped
    assert json.loads(packet(KEY, "b", "s", 1, Cmd(), {"ttl_s": 0.0}))["ttl"] == 0.25    # missing/zero -> default
    assert abs(json.loads(packet(KEY, "b", "s", 1, Cmd(), {}))["t"] - time.time()) < 5   # laptop wall clock


def test_kick_key_zeroes_motion_and_never_rides_an_estop():
    p = {"max_vx": 0.3, "max_vy": 0.15, "max_wz": 1.0}
    msg = json.loads(packet(KEY, "blue", "abc", 8, Cmd(0.3, 0.1, 0.5), p, t=1.0, kick={"id": "a1b2c3d4", "side": "right"}))
    assert msg["kick"] == {"id": "a1b2c3d4", "side": "right"} and (msg["vx"], msg["vy"], msg["wz"]) == (0.0, 0.0, 0.0)
    assert db.verify(KEY, msg)                                               # the MAC covers the kick key
    ab = json.loads(packet(KEY, "blue", "abc", 9, Cmd(0.3), p, t=1.0, kick={"id": "a1b2c3d4", "abort": True, "side": "x"}))
    assert ab["kick"] == {"id": "a1b2c3d4", "abort": True} and ab["vx"] == 0.0
    es = json.loads(packet(KEY, "blue", "abc", 10, Cmd(), p, t=1.0, estop=True, kick={"id": "k", "side": "left"}))
    assert es["estop"] is True and "kick" not in es                          # an e-stop packet stays an e-stop packet
    assert "kick" not in json.loads(packet(KEY, "blue", "abc", 11, Cmd(0.2), p, t=1.0))   # off: today's packet
    for bad in ({"id": "x y", "side": "right"}, {"id": "", "side": "left"}, {"id": "k" * 33, "side": "left"},
                {"id": "k1", "side": "middle"}, {"id": "k1"}, {"id": 7, "side": "left"}, {"id": "k1", "abort": 1}, "k1"):
        with pytest.raises(ValueError):
            kick_field(bad)


def test_hard_ceilings_override_params():
    wild = {"max_vx": 9, "max_vy": 9, "max_wz": 9}
    assert clamp_cmd(Cmd(3, -3, 30), wild) == (CEIL["vx"], -CEIL["vy"], CEIL["wz"])
    assert clamp_cmd(Cmd(0.4, 0.2, 1.5), {"max_vx": 0.3, "max_vy": 0.15, "max_wz": 1.0}) == (0.3, 0.15, 1.0)
    assert clamp_cmd(Cmd(math.nan, math.inf, -math.inf), wild) == (0.0, 0.0, 0.0)
    assert clamp_cmd(Cmd(0.2, 0, 0), {"max_vx": 0.0})[0] == 0.0


class FakeBridge:
    """Pi stand-in running the real BridgeCore admission: acks only accepted packets,
    then sends garbage and a forged (unsigned) ack that must both be ignored."""

    def __init__(self, robot_id="blue", key=KEY, forge=True):
        self.core = db.BridgeCore(key, robot_id)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.port, self.got, self.run, self.forge = self.sock.getsockname()[1], [], True, forge
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.run:
            try:
                data, addr = self.sock.recvfrom(4096)
            except (socket.timeout, OSError):
                continue
            ok, seq, _err = self.core.on_packet(data, time.monotonic(), addr[0])
            if not ok:
                continue
            self.got.append(json.loads(data))
            imu = {"level": "ok", "tilt_deg": 1.5, "pulse_density": 0.1}
            self.sock.sendto(self.core.make_ack(seq, "stock", imu, self.core.snapshot(time.monotonic())), addr)
            self.sock.sendto(b"not json", addr)  # garbage must be ignored
            if self.forge:
                self.sock.sendto(json.dumps({"v": 2, "ack": seq + 1000, "profile": "evil"}).encode(), addr)

    def close(self):
        self.run = False
        self.sock.close()


def _wait(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_send_ack_status_and_stop_all(key_file):
    echo = FakeBridge(forge=False)
    robots = [RobotCfg("blue", "blue", 10, "127.0.0.1", "stock"), RobotCfg("red", "red", 11, "", "stock")]
    params = {"max_vx": 0.3, "max_vy": 0.15, "max_wz": 1.0, "ttl_s": 0.25}
    link = Link(robots, params, port=echo.port, resolve=lambda h: h, key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        for _ in range(3):
            link.send({"blue": Cmd(1.0, 0.0, 0.5), "red": Cmd(0.2, 0, 0)})
        assert _wait(lambda: link.status()["blue"]["acks"] >= 3)
        st = link.status()
        b = st["blue"]
        assert b["connected"] and b["profile"] == "stock" and b["imu"]["level"] == "ok" and b["auth"] == "ok"
        assert b["rtt_ms"] is not None and b["rtt_ms"] < 500 and b["ack_age"] < 1.0
        assert [m["seq"] for m in echo.got[:3]] == [1, 2, 3]
        assert echo.got[0]["vx"] == 0.3            # params cap applied at the link
        assert st["red"]["error"] == "no host" and st["red"]["sent"] == 0
        params["ttl_s"] = 0.5                     # live param edits reach the link
        link.stop_all()
        assert _wait(lambda: len(echo.got) >= 6)
        assert all(m["vx"] == m["vy"] == m["wz"] == 0 for m in echo.got[3:6])
        assert echo.got[-1]["ttl"] == 0.5
        assert link.drain_acks() and not link.drain_acks()
    finally:
        link.close()
        echo.close()


def test_send_with_kicks_reaches_the_bridge_and_kick_acks_land_in_extra(key_file):
    echo = FakeBridge(forge=False)
    link = Link([RobotCfg("blue", "blue", 10, "127.0.0.1", "stock")], {"max_vx": 0.3}, port=echo.port,
                resolve=lambda h: h, key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        link.send({"blue": Cmd(0.3)}, kicks={"blue": {"id": "k1", "side": "right"}})
        link.send({"blue": Cmd(0.3)}, estop={"blue"}, kicks={"blue": {"id": "k1", "side": "right"}})
        link.send({"blue": Cmd(0.3)})
        assert _wait(lambda: len(echo.got) >= 3)
        assert echo.got[0]["kick"] == {"id": "k1", "side": "right"} and echo.got[0]["vx"] == 0.0
        assert "kick" not in echo.got[1] and echo.got[1]["estop"] is True
        assert "kick" not in echo.got[2] and echo.got[2]["vx"] == 0.3
        st = link._st["blue"]                       # an ack "kick" block (newer bridges) reaches status extra
        msg = {"v": 2, "robot": "blue", "sid": link.sid, "ack": st["seq"] + 100, "ok": True,
               "kick": {"id": "k1", "side": "right", "phase": "playing", "ok": None, "why": None, "ms": 1700}}
        assert link.handle_ack(db.sign(KEY, msg), "127.0.0.1", time.monotonic()) == "blue"
        assert link.status()["blue"]["extra"]["kick"]["phase"] == "playing"
    finally:
        link.close()
        echo.close()


def test_forged_ack_flags_bad_ack_and_good_ack_clears_it(key_file):
    echo = FakeBridge(forge=True)
    link = Link([RobotCfg("blue", "blue", 10, "127.0.0.1", "stock")], {}, port=echo.port, resolve=lambda h: h,
                key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        link.send({"blue": Cmd(0.1, 0, 0)})
        assert _wait(lambda: link.status()["blue"]["bad_acks"] >= 1)
        st = link.status()["blue"]
        assert st["auth"] == "bad_ack" and st["acks"] == 1 and st["profile"] == "stock"  # forged "evil" ignored
        # A newer genuine ack clears the flag.
        now = time.monotonic() + 1
        good = echo.core.make_ack(2, "stock", None, {})
        assert link.handle_ack(good, "127.0.0.1", now) == "blue" and link.status()["blue"]["auth"] == "ok"
        # Replaying that ack gives no liveness credit.
        assert link.handle_ack(good, "127.0.0.1", now + 1) is None and link.status()["blue"]["acks"] == 2
    finally:
        link.close()
        echo.close()


def test_ack_for_other_session_or_robot_rejected(key_file):
    link = Link([RobotCfg("blue", "blue", 10, "10.9.9.9", "stock")], {}, resolve=lambda h: h, key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "10.9.9.9")
        base = {"v": 2, "robot": "blue", "sid": link.sid, "ack": 1, "ok": True}
        assert link.handle_ack(db.sign(KEY, {**base, "sid": "oldsession"}), "10.9.9.9", 1.0) is None
        assert link.handle_ack(db.sign(KEY, {**base, "robot": "red"}), "10.9.9.9", 1.0) is None
        assert link.handle_ack(db.sign(b"w" * 32, base), "10.9.9.9", 1.0) is None
        assert link.status()["blue"]["bad_acks"] == 3 and link.status()["blue"]["auth"] == "bad_ack"
        assert link.handle_ack(db.sign(KEY, base), "10.9.9.9", 2.0) == "blue"
    finally:
        link.close()


def test_wrong_robot_and_old_session_not_acked(key_file):
    """End to end: a link addressed to 'blue' gets nothing from a bridge configured as 'red';
    a restarted link (new sid) resumes on the same bridge."""
    red = FakeBridge(robot_id="red", forge=False)
    cfg = [RobotCfg("blue", "blue", 10, "127.0.0.1", "stock")]
    link = Link(cfg, {}, port=red.port, resolve=lambda h: h, key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        link.send({"blue": Cmd(0.1, 0, 0)})
        assert _wait(lambda: red.core.stats["robot"] >= 1)
        time.sleep(0.1)
        assert link.status()["blue"]["acks"] == 0 and not red.got
    finally:
        link.close()
        red.close()
    blue = FakeBridge(robot_id="blue", forge=False)
    try:
        first = Link(cfg, {}, port=blue.port, resolve=lambda h: h, key_file=key_file)
        assert _wait(lambda: first.status()["blue"]["addr"] == "127.0.0.1")
        first.send({"blue": Cmd(0.1, 0, 0)})
        assert _wait(lambda: first.status()["blue"]["acks"] == 1)
        first.close()
        second = Link(cfg, {}, port=blue.port, resolve=lambda h: h, key_file=key_file)   # laptop restart
        assert _wait(lambda: second.status()["blue"]["addr"] == "127.0.0.1")
        second.send({"blue": Cmd(0.2, 0, 0)})
        assert _wait(lambda: second.status()["blue"]["acks"] == 1)
        assert blue.core.sid == second.sid != first.sid and blue.core.stats["sessions"] == 2
        second.close()
    finally:
        blue.close()


def test_missing_key_sends_nothing(tmp_path):
    echo = FakeBridge(forge=False)
    link = Link([RobotCfg("blue", "blue", 10, "127.0.0.1", "stock")], {}, port=echo.port, resolve=lambda h: h,
                key_file=tmp_path / "nope.key")
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        link.send({"blue": Cmd(0.1, 0, 0)})
        st = link.status()["blue"]
        assert st["auth"] == "missing_key" and "missing" in st["auth_error"] and st["sent"] == 0
        assert echo.core.stats["rx"] == 0
    finally:
        link.close()
        echo.close()


def test_keygen_writes_0600_and_refuses_overwrite(tmp_path):
    path = write_key(tmp_path / "cfg" / "link.key")
    assert (path.stat().st_mode & 0o777) == 0o600 and len(db.load_key(str(path))) == 32
    with pytest.raises(FileExistsError):
        write_key(path)
    old = path.read_text()
    write_key(path, force=True)
    assert path.read_text() != old and (path.stat().st_mode & 0o777) == 0o600


def test_unknown_sender_ignored(key_file):
    link = Link([RobotCfg("blue", "blue", 10, "10.9.9.9", "stock")], {}, resolve=lambda h: h, key_file=key_file)
    try:
        assert link.handle_ack(b'{"ack": 1}', "127.0.0.2", time.monotonic()) is None
        assert link.handle_ack(b'{"nope": 1}', "10.9.9.9", time.monotonic()) is None
    finally:
        link.close()


def test_udp_host_overrides_ssh_host_and_status_fields(key_file):
    """udp_host (LAN) ranks over the ssh alias; RTT p95, loss and new ack fields reach status."""
    echo = FakeBridge(forge=False)
    resolved = []

    def resolve(h):
        resolved.append(h)
        return "127.0.0.1" if h == "lan-pi" else "100.102.191.86"

    link = Link([RobotCfg("blue", "blue", 10, "mts", "stock")], {}, port=echo.port, resolve=resolve,
                key_file=key_file, udp_hosts={"blue": "lan-pi"})
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        st = link.status()["blue"]
        assert sorted(resolved) == ["lan-pi", "mts"]                  # both are candidates; lan-pi ranks first
        assert st["via"] == "udp_host" and st["host"] == "lan-pi" and not st["tailscale"]
        for _ in range(12):
            link.send({"blue": Cmd(0.1, 0, 0)})
        assert _wait(lambda: link.status()["blue"]["acks"] >= 12)
        time.sleep(0.6)                                   # past LOSS_AFTER_S
        st = link.status()["blue"]
        assert st["rtt_p95_ms"] is not None and st["loss"] == 0.0
        good = db.sign(KEY, {"v": 2, "robot": "blue", "sid": link.sid, "ack": 999, "ok": True,
                             "hold": "imu", "imu_hold": True, "mux_ok": False})
        assert link.handle_ack(good, "127.0.0.1", time.monotonic()) == "blue"
        st = link.status()["blue"]
        assert st["imu_hold"] is True and st["mux_ok"] is False and st["hold"] == "imu" and st["extra"]["imu_hold"]
    finally:
        link.close()
        echo.close()


def test_ssh_host_used_without_udp_host_and_tailscale_flagged(key_file):
    link = Link([RobotCfg("blue", "blue", 10, "mts", "stock")], {}, resolve=lambda h: "100.102.191.86",
                key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "100.102.191.86")
        st = link.status()["blue"]
        assert st["via"] == "ssh" and st["tailscale"] and st["loss"] is None
    finally:
        link.close()


def test_loss_counts_unacked_packets(key_file):
    link = Link([RobotCfg("blue", "blue", 10, "10.9.9.9", "stock")], {}, port=9, resolve=lambda h: "127.0.0.1",
                key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        for _ in range(10):
            link.send({"blue": Cmd()})
        time.sleep(0.6)
        assert link.status()["blue"]["loss"] == 1.0
    finally:
        link.close()


# ---- v1.1: e-stop over the link, fast-play ceiling (2026-11-23) --------------------------
def test_ceiling_allows_fast_play_but_stays_a_hard_cap():
    assert CEIL == {"vx": 1.5, "vy": 0.3, "wz": 2.0}
    assert clamp_cmd(Cmd(0.75, 0, 0), {"max_vx": 0.75})[0] == 0.75
    assert clamp_cmd(Cmd(5.0, 0, 0), {"max_vx": 3.0})[0] == 1.5
    assert clamp_cmd(Cmd(1.2, 0, 0), {"max_vx": 1.2})[0] == 1.2


def test_estop_packet_is_signed_and_motionless():
    raw = packet(KEY, "blue", "abc", 9, Cmd(0.5, 0.1, 1.0), {"max_vx": 0.75}, t=3.0, estop=True)
    msg = json.loads(raw)
    assert msg["estop"] is True and msg["vx"] == msg["vy"] == msg["wz"] == 0.0
    assert db.verify(KEY, msg)                                      # the flag is under the MAC
    assert db.parse_packet(raw, KEY).vx == 0.0                      # an older bridge reads it as a zero command
    assert "estop" not in json.loads(packet(KEY, "blue", "abc", 10, Cmd(), {}, t=3.1))


def test_estop_burst_and_estopped_ack(key_file):
    echo = FakeBridge(forge=False)
    link = Link([RobotCfg("blue", "blue", 10, "127.0.0.1", "stock")], {"max_vx": 0.3}, port=echo.port,
                resolve=lambda h: h, key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        t0 = time.monotonic()
        assert link.estop() == ["blue"]
        assert time.monotonic() - t0 >= 0.07                        # 5 packets, 20 ms apart
        assert _wait(lambda: len(echo.got) >= 5)
        assert all(m.get("estop") is True and m["vx"] == 0 for m in echo.got[:5])
        assert [m["seq"] for m in echo.got[:5]] == [1, 2, 3, 4, 5]
        assert link.status()["blue"]["estop_sent"] == 5
        assert link.status()["blue"]["estopped"] is not False   # True from a v1.1 BridgeCore, None from an older one
        ack = db.sign(KEY, {"v": 2, "robot": "blue", "sid": link.sid, "ack": 99, "ok": True, "estopped": True})
        assert link.handle_ack(ack, "127.0.0.1", time.monotonic()) == "blue"
        assert link.status()["blue"]["estopped"] is True
    finally:
        link.close()
        echo.close()


def test_ack_gz_yaw_rate_samples(key_file):
    """Acks with the measured yaw rate (drive_bridge.YawRate "gz") become (t, yaw, wz) samples on the laptop
    clock (receipt - age - rtt/2); acks without it (older bridges) are accepted as before."""
    robots = [RobotCfg("blue", "blue", 10, "127.0.0.1", "stock")]
    link = Link(robots, {}, port=9, resolve=lambda h: h, key_file=key_file)
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1")
        core = db.BridgeCore(KEY, "blue")
        core.sid = link.sid

        def ack(seq, now, gz=None, sent=None):
            link._sent_t["blue"][seq] = [sent if sent is not None else now - 0.04, False]
            return link.handle_ack(core.make_ack(seq, "stock", None, {}, gz=gz), "127.0.0.1", now)

        assert ack(1, 100.0) == "blue" and link.gyro("blue") == [] and link.status()["blue"]["gyro_age"] is None
        assert ack(2, 100.1, {"wz": 0.5, "yaw": 1.0, "n": 10, "ms": 10}) == "blue"
        (t, yaw, wz), = link.gyro("blue")
        assert t == pytest.approx(100.1 - 0.010 - 0.020) and (yaw, wz) == (1.0, 0.5)
        ack(3, 100.13, {"wz": 0.5, "yaw": 1.0, "n": 10, "ms": 40})              # same IMU sample: not repeated
        ack(4, 100.16, {"wz": 0.5, "yaw": 1.03, "n": 13, "ms": 5})
        assert [g[1] for g in link.gyro("blue")] == [1.0, 1.03]
        ack(5, 100.2, {"wz": "x", "yaw": 1.0, "n": 14, "ms": 5})               # malformed: ignored, ack still counts
        ack(6, 100.23, {"wz": 0.1, "yaw": 0.01, "n": 2, "ms": 5})               # bridge restarted: history cleared
        assert [g[1] for g in link.gyro("blue")] == [0.01]
        assert link.status()["blue"]["acks"] == 6 and "gz" not in link.status()["blue"]["extra"]
    finally:
        link.close()


def test_zeroed_when_the_bridge_ttl_must_have_run_out_or_it_holds(key_file):
    """The bridge zeroes after the packet ttl without packets (0.25 s), long before "no link" (CONNECTED_AGE_S 1 s):
    status "zeroed" says the walker is getting zero, so the app ramps the next command from zero (App._link_watch)."""
    from fc.link import CONNECTED_AGE_S, ZERO_MARGIN_S, packet_ttl
    params = {"ttl_s": 0.25}
    link = Link([RobotCfg("blue", "blue", 10, "", "stock")], params, port=9, resolve=lambda h: None, key_file=key_file)
    try:
        st = link._st["blue"]
        assert link.status()["blue"]["zeroed"]                          # never acked
        limit = packet_ttl(params) + ZERO_MARGIN_S
        assert limit < CONNECTED_AGE_S
        for age, zeroed in ((0.03, False), (limit - 0.05, False), (limit + 0.05, True), (0.8, True)):
            st["last_ack_t"] = time.monotonic() - age
            s = link.status()["blue"]
            assert s["zeroed"] == zeroed and s["connected"], (age, s["zeroed"])
        st["last_ack_t"], st["extra"] = time.monotonic(), {"hold": "imu_stall"}   # fresh ack, but the bridge holds
        assert link.status()["blue"]["zeroed"]
        st["extra"] = {"hold": None}
        assert not link.status()["blue"]["zeroed"]
    finally:
        link.close()


# ---- candidate addresses and probing (Dec 3: the Dec 2 dead-Tailscale link) ------------------
TS, LAN = "100.102.191.86", "10.5.6.112"
DEC2 = [("udp_host", TS), ("udp_host", LAN), ("mdns", "mts.local"), ("ssh", "mts"), ("tailscale", TS)]
DEC2_DNS = {TS: TS, LAN: LAN, "mts.local": LAN, "mts": TS}


class FakeSock:
    """Records (address, packet) per sendto; addresses in `dead` raise like a stopped Tailscale."""

    def __init__(self, dead=()):
        self.out, self.dead = [], set(dead)

    def sendto(self, data, addr):
        if addr[0] in self.dead:
            raise OSError(65, "No route to host")
        self.out.append((addr[0], json.loads(data)))

    def recvfrom(self, _n):
        time.sleep(0.05)
        raise socket.timeout

    def close(self):
        pass

    def to(self):
        """Addresses of the packets since the last call."""
        out, self.out = [a for a, _ in self.out], []
        return out


def _probe_link(key_file, hosts, dns, dead=(), probe=True, robots=None):
    robots = robots or [RobotCfg(rid, rid, 10 + i, "", "stock") for i, rid in enumerate(hosts)]
    link = Link(robots, {}, resolve=lambda h: dns.get(h), key_file=key_file, hosts=hosts, probe=probe)
    link.sock.close()
    link.sock = FakeSock(dead)
    assert _wait(lambda: not link._resolving)
    return link


def _age(link, rid, s):
    """Move this robot's clock-stamped state s seconds into the past (no sleeping through NOACK_S)."""
    st = link._st[rid]
    st["t0"] = None if st["t0"] is None else st["t0"] - s
    st["last_ack_t"] = None if st["last_ack_t"] is None else st["last_ack_t"] - s
    for c in st["cands"]:
        c["ack_t"] = None if c["ack_t"] is None else c["ack_t"] - s
    link._resolve_t[rid] -= s


def _ack(link, rid, ip, seq=None):
    seq = link._st[rid]["seq"] if seq is None else seq
    return link.handle_ack(db.sign(KEY, {"v": 2, "robot": rid, "sid": link.sid, "ack": seq, "ok": True}), ip,
                           time.monotonic())


def test_candidate_hosts_order_and_dedup():
    from fc.link import candidate_hosts
    r = RobotCfg("blue", "blue", 10, "mts", "stock")
    venue = {"tailscale": TS, "mdns": "mts.local"}
    assert candidate_hosts(r, TS, LAN, venue) == DEC2[:4]                       # Tailscale given once, ranked first
    assert candidate_hosts(r, "", LAN, venue) == [("udp_host", LAN), ("mdns", "mts.local"), ("ssh", "mts"),
                                                  ("tailscale", TS)]
    assert candidate_hosts(RobotCfg("x", "x", 1, "", "stock"), "", "", None) == []
    assert candidate_hosts(r, " ", "", "bad") == [("ssh", "mts")]


def test_dec2_dead_tailscale_first_locks_onto_the_lan_address(key_file):
    """Dec 2: --udp-host was a dead Tailscale address; robots.json's LAN address answers. The link probes after
    NOACK_S without acks, locks onto the LAN address on its first ack and stops sending to the dead one."""
    from fc.link import NOACK_S
    link = _probe_link(key_file, {"blue": DEC2}, DEC2_DNS, dead={TS})
    try:
        assert link._by_addr == {TS: {"blue"}, LAN: {"blue"}}
        link.send({"blue": Cmd()})                              # first NOACK_S: the first candidate alone
        st = link.status()["blue"]
        assert link.sock.to() == [] and st["addr"] == TS and st["tailscale"] and not st["probing"]
        assert st["error"].startswith("send:") and st["sent"] == 0
        _age(link, "blue", NOACK_S + 0.05)
        link.send({"blue": Cmd()})                              # no ack for NOACK_S: every address, same packet
        sent = link.sock.out
        assert [a for a, _ in sent] == [LAN] and sent[0][1]["seq"] == 2   # the dead one raised, LAN still got it
        link.sock.to()
        st = link.status()["blue"]
        assert st["probing"] and st["sent"] == 1 and st["error"] is None
        assert [c["error"] for c in st["candidates"]][:2] == ["send: [Errno 65] No route to host", None]
        assert _ack(link, "blue", LAN) == "blue"
        for _ in range(30):
            link.send({"blue": Cmd()})
        assert link.sock.to() == [LAN] * 30
        st = link.status()["blue"]
        assert st["addr"] == LAN and st["host"] == LAN and st["via"] == "udp_host" and not st["tailscale"]
        assert not st["probing"] and st["connected"]
        assert [c["ip"] for c in st["candidates"]] == [TS, LAN, LAN, TS, TS] and st["candidates"][1]["ack_age"] < 1
        assert st["candidates"][2]["ack_age"] is not None      # mts.local is the same address: credited too
    finally:
        link.close()


def test_robot_answering_on_its_first_candidate_never_probes(key_file):
    from fc.link import NOACK_S
    link = _probe_link(key_file, {"blue": [("udp_host", LAN), ("tailscale", TS)]}, DEC2_DNS)
    try:
        for _ in range(10):
            link.send({"blue": Cmd()})
            assert _ack(link, "blue", LAN) == "blue"
            _age(link, "blue", NOACK_S / 3)                    # acks keep coming: never NOACK_S without one
            assert not link.status()["blue"]["probing"]
        assert set(link.sock.to()) == {LAN}
    finally:
        link.close()


def test_acks_stop_back_to_probe_then_a_better_candidate_wins(key_file):
    from fc.link import CONNECTED_AGE_S, NOACK_S
    assert NOACK_S > CONNECTED_AGE_S                            # a blip the app rides out does not switch
    A, B = "10.0.0.1", "10.0.0.2"
    link = _probe_link(key_file, {"blue": [("udp_host", A), ("mdns", B)]}, {A: A, B: B})
    try:
        link.send({"blue": Cmd()})
        _age(link, "blue", NOACK_S + 0.05)
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A, A, B]
        _ack(link, "blue", B)                                   # only the worse one answers: use it, and keep
        link.send({"blue": Cmd()})                              # trying the better one (it may come back)
        assert link.sock.to() == [A, B] and link.status()["blue"]["addr"] == B
        _age(link, "blue", 1.5)                                 # a short gap: keep the address
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A, B] and not link.status()["blue"]["probing"]
        _age(link, "blue", NOACK_S)                             # acks stopped NOACK_S ago: probe again
        link.send({"blue": Cmd()})
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A, B, A, B] and link.status()["blue"]["probing"]
        seq = link._st["blue"]["seq"]
        _ack(link, "blue", B, seq - 1)                          # both answer during the probe ...
        _ack(link, "blue", A, seq)
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A]                            # ... the better-ranked one wins
        assert link.status()["blue"]["addr"] == A
        _ack(link, "blue", B)                                   # the worse one still answering: A stays
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A]
    finally:
        link.close()


def test_estop_reaches_every_candidate_probing_or_locked(key_file):
    from fc.link import NOACK_S
    A, B = "10.0.0.1", "10.0.0.2"
    link = _probe_link(key_file, {"blue": [("udp_host", A), ("mdns", B), ("tailscale", TS)]}, {A: A, B: B, TS: TS},
                       dead={TS})
    try:
        link.send({"blue": Cmd()})
        _age(link, "blue", NOACK_S + 0.05)
        link.sock.to()
        assert link.estop(gap_s=0) == ["blue"]                 # probing: all of them (the dead one raises)
        sent = link.sock.out
        assert [a for a, _ in sent] == [A, B] * 5 and all(m["estop"] for _, m in sent)
        assert [m["seq"] for _, m in sent[::2]] == [m["seq"] for _, m in sent[1::2]]   # same packet per address
        assert link.status()["blue"]["estop_sent"] == 5
        link.sock.to()
        _ack(link, "blue", B)
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A, B]                         # on B: ordinary packets to B and the better A
        link.estop(burst=1)
        assert link.sock.to() == [A, B]                         # e-stop: every resolved one (TS raises)
        assert link.status()["blue"]["estop_sent"] == 6
        link.stop_all(burst=1)
        assert link.sock.to() == [A, B]
    finally:
        link.close()


def test_probe_off_is_the_single_address_link(key_file, monkeypatch):
    from fc.link import NOACK_S
    monkeypatch.setenv("FC_LINK_PROBE", "0")
    asked = []
    link = Link([RobotCfg("blue", "blue", 10, "", "stock")], {}, key_file=key_file, hosts={"blue": DEC2},
                resolve=lambda h: asked.append(h) or DEC2_DNS.get(h))
    link.sock.close()
    link.sock = FakeSock(dead={TS})
    try:
        assert _wait(lambda: not link._resolving) and asked == [TS] and not link.probe
        link.send({"blue": Cmd()})
        assert link.status()["blue"]["error"].startswith("send:")
        for _ in range(3):
            _age(link, "blue", NOACK_S + RESOLVE_RETRY_S)      # a failed send re-resolves it, as before
            link.send({"blue": Cmd()})
        assert _wait(lambda: not link._resolving)
        st = link.status()["blue"]
        assert link.sock.to() == [] and not st["probing"] and st["addr"] == TS and len(st["candidates"]) == 1
        assert set(asked) == {TS} and link._by_addr == {TS: {"blue"}}
    finally:
        link.close()


def test_resolution_never_runs_on_the_send_path(key_file):
    """A .local lookup can take seconds: it runs in a background thread; send() stays fast meanwhile."""
    from fc.link import NOACK_S
    A = "10.0.0.1"
    gate, threads = threading.Event(), []

    def resolve(h):
        threads.append(threading.current_thread())
        if h == "slow.local":
            gate.wait(5)
            return "10.0.0.9"
        return A
    link = Link([RobotCfg("blue", "blue", 10, "", "stock")], {}, key_file=key_file, resolve=resolve,
                hosts={"blue": [("udp_host", A), ("mdns", "slow.local")]})
    link.sock.close()
    link.sock = FakeSock()
    try:
        assert _wait(lambda: link.status()["blue"]["addr"] == A)
        link.send({"blue": Cmd()})
        _age(link, "blue", NOACK_S + RESOLVE_RETRY_S)          # probing, and a resolve round is due
        t0 = time.monotonic()
        for _ in range(30):
            link.send({"blue": Cmd()})
        assert time.monotonic() - t0 < 0.2
        assert link.sock.to() == [A] * 31 and link.status()["blue"]["probing"]
        assert threading.main_thread() not in threads and ("blue", 1) in link._resolving
        gate.set()
        assert _wait(lambda: link.status()["blue"]["candidates"][1]["ip"] == "10.0.0.9")
        link.send({"blue": Cmd()})
        assert link.sock.to() == [A, "10.0.0.9"]
    finally:
        gate.set()
        link.close()


def test_probe_re_resolves_a_changed_address(key_file):
    """DHCP gave the robot a new address: while probing, mts.local is looked up again and the new address is used
    (the old one stops mapping acks to the robot)."""
    from fc.link import NOACK_S
    dns = {LAN: LAN, "mts.local": LAN}
    link = _probe_link(key_file, {"blue": [("udp_host", LAN), ("mdns", "mts.local")]}, dns)
    try:
        link.send({"blue": Cmd()})
        dns["mts.local"] = "10.5.6.200"
        _age(link, "blue", NOACK_S + RESOLVE_RETRY_S)
        link.send({"blue": Cmd()})
        assert _wait(lambda: link.status()["blue"]["candidates"][1]["ip"] == "10.5.6.200")
        assert link._by_addr == {LAN: {"blue"}, "10.5.6.200": {"blue"}}
        link.sock.to()
        _ack(link, "blue", "10.5.6.200")
        link.send({"blue": Cmd()})
        assert link.sock.to() == [LAN, "10.5.6.200"] and link.status()["blue"]["via"] == "mdns"
    finally:
        link.close()


def test_an_address_two_robots_list_goes_by_the_signed_robot_name(key_file):
    """Review Dec 3: the router gave red blue's recorded address (robots.json udp_host 10.5.6.112), fcnet passed it as
    red's --udp-host. Both robots list it; the ack's signed robot name decides, so neither blocks the other. Blue's
    copies there reach red's bridge, which drops them as the wrong robot (no ack)."""
    from fc.link import NOACK_S
    BLUE_NOW = "10.5.6.50"
    hosts = {"blue": [("udp_host", LAN), ("mdns", "mts.local")], "red": [("udp_host", LAN), ("udp_host", "10.5.6.37")]}
    link = _probe_link(key_file, hosts, {LAN: LAN, "mts.local": BLUE_NOW, "10.5.6.37": "10.5.6.37"})
    try:
        assert link._by_addr == {LAN: {"blue", "red"}, BLUE_NOW: {"blue"}, "10.5.6.37": {"red"}}
        link.send({"blue": Cmd(), "red": Cmd()})
        assert _ack(link, "red", LAN) == "red"                  # red answers at the shared address
        _age(link, "blue", NOACK_S + 0.05)
        link.sock.to()
        link.send({"blue": Cmd()})
        assert link.sock.to() == [LAN, BLUE_NOW]                # blue probes; only its mDNS address answers
        assert _ack(link, "blue", BLUE_NOW) == "blue"
        link.send({"blue": Cmd(), "red": Cmd()})
        assert link.sock.to() == [LAN, BLUE_NOW, LAN]           # blue: its live one and the better LAN; red: LAN
        st = link.status()
        assert st["blue"]["addr"] == BLUE_NOW and st["red"]["addr"] == LAN and st["red"]["connected"]
        assert link.handle_ack(db.sign(KEY, {"v": 2, "robot": "green", "sid": link.sid, "ack": 99}), LAN,
                               time.monotonic()) is None        # a robot with no candidate there: ignored
    finally:
        link.close()


def test_no_candidate_resolves_names_them_all(key_file):
    link = _probe_link(key_file, {"blue": [("mdns", "mts.local"), ("ssh", "mts")]}, {})
    try:
        assert link.status()["blue"]["error"] == "cannot resolve mts.local, mts"
        link.send({"blue": Cmd()})
        assert link.sock.to() == [] and link.status()["blue"]["sent"] == 0
    finally:
        link.close()


def test_bridge_drops_probe_duplicates():
    """What probing relies on: the same signed packet reaching the bridge by two addresses is admitted (and acked)
    once; the copy is a replay with no effect, an e-stop copy included."""
    core = db.BridgeCore(KEY, "blue")
    one = packet(KEY, "blue", "s1", 1, Cmd(0.2, 0, 0), {}, t=100.0)
    assert core.on_packet(one, 1.0, LAN)[0] and core.on_packet(one, 1.001, TS) == (False, 1, "old_seq")
    assert core.cmd_time == 1.0 and core.stats["ok"] == 1 and core.stats["replay"] == 1
    late = packet(KEY, "blue", "s1", 2, Cmd(), {}, t=100.03)
    two = packet(KEY, "blue", "s1", 3, Cmd(), {}, t=100.06)
    assert core.on_packet(two, 1.06, LAN)[0] and not core.on_packet(late, 1.07, TS)[0]   # slower path, older seq
    stop = packet(KEY, "blue", "s1", 4, Cmd(), {}, t=100.1, estop=True)
    assert core.on_packet(stop, 1.1, LAN)[0] and core.estopped and core.stats["estop"] == 1
    assert not core.on_packet(stop, 1.11, TS)[0] and core.stats["estop"] == 1


def test_settled_on_the_best_address_stops_looking_up_worse_names(key_file):
    """Review Dec 3: an mDNS name the venue never resolves was looked up (ssh -G + DNS) every RESOLVE_RETRY_S for the
    whole session. Settled on a better address, names ranked below it are left alone."""
    from fc.link import RESOLVE_RETRY_S
    calls = []
    dns = {LAN: LAN}

    def resolve(h):
        calls.append(h)
        return dns.get(h)
    link = Link([RobotCfg("blue", "blue", 10, "", "stock")], {}, resolve=resolve, key_file=key_file,
                hosts={"blue": [("udp_host", LAN), ("mdns", "mts.local")]})
    link.sock.close()
    link.sock = FakeSock()
    try:
        assert _wait(lambda: not link._resolving) and sorted(calls) == [LAN, "mts.local"]
        link.send({"blue": Cmd()})
        _ack(link, "blue", LAN)
        for _ in range(3):   # acks keep coming; each send is past the lookup throttle
            link._resolve_t["blue"] -= RESOLVE_RETRY_S + 0.1
            link.send({"blue": Cmd()})
            _ack(link, "blue", LAN)
        assert _wait(lambda: not link._resolving) and calls.count("mts.local") == 1
    finally:
        link.close()
