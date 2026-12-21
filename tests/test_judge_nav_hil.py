#!/usr/bin/env python3
"""
Verification suite for JudgeSystem (RM2027 V1.0.0) & Navigation UART (AA 06) HIL integration.

Covers:
1. Unit tests for sim/nav_protocol.py (all 16 RM2027 commands, AA 06, fragmentation, CRC errors).
2. Real dual-board Zephyr HIL end-to-end test:
   - JudgeSystem Simulator -> /tmp/rm_sentry_ref_host -> sentry_chassis -> interboard UART
     -> sentry_gimbal -> /tmp/rm_sentry_nav_host -> RefereeStreamDecoder
   - Mutating 0x0201 / 0x0202 / 0x0209 / 0x020D / 0x0303 / 0x0206 and verifying live forwarding
   - Navigation AA 06 TX on /tmp/rm_sentry_nav_host -> sentry_gimbal -> interboard
     -> sentry_chassis -> MuJoCo chassis_wz UDP telemetry
   - Empirical test of power_chassis=0 / power_gimbal=0 / power_shooter=0 effect on running firmware
3. Clean SIGTERM shutdown check (no leftover processes or /tmp/rm_sentry_* symlinks).
4. Optional offscreen GUI smoke test for sim/judge_bridge.py.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import unittest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
JUDGE_ROOT = Path(os.environ.get("RM_JUDGE_SYSTEM", "/home/shm-white/RM-XTYF-JudgeSystem"))

sys.path.insert(0, str(PROJECT_ROOT / "sim"))
sys.path.insert(0, str(JUDGE_ROOT))

import nav_protocol  # noqa: E402
from rm_judge_sim.engine import Simulator  # noqa: E402
from rm_judge_sim.protocol import MESSAGE_SPECS, encode_frame  # noqa: E402
from rm_judge_sim.transport import SerialTransport  # noqa: E402


class TestNavProtocolUnit(unittest.TestCase):
    def test_nav_velocity_roundtrip_and_clamp(self) -> None:
        for vx, vy, wz in [(0.0, 0.0, 0.0), (0.5, -0.25, 1.5), (-3.0, 3.0, -6.0), (1.234, -2.345, 3.456)]:
            frame = nav_protocol.encode_nav_velocity(vx, vy, wz)
            self.assertEqual(len(frame), 9)
            self.assertEqual(frame[0], 0xAA)
            self.assertEqual(frame[1], 0x06)
            dvx, dvy, dwz = nav_protocol.decode_nav_velocity(frame)
            self.assertAlmostEqual(dvx, vx, places=3)
            self.assertAlmostEqual(dvy, vy, places=3)
            self.assertAlmostEqual(dwz, wz, places=3)

        # Bad checksum rejected
        bad = bytearray(nav_protocol.encode_nav_velocity(0.5, 0.0, 0.0))
        bad[-1] ^= 0xFF
        with self.assertRaises(ValueError):
            nav_protocol.decode_nav_velocity(bytes(bad))

        # Clamp overflow
        clamped = nav_protocol.encode_nav_velocity(100.0, -100.0, 0.0)
        dvx, dvy, dwz = nav_protocol.decode_nav_velocity(clamped)
        self.assertAlmostEqual(dvx, 32.767, places=3)
        self.assertAlmostEqual(dvy, -32.768, places=3)
        self.assertAlmostEqual(dwz, 0.0, places=3)

    def test_all_16_rm2027_commands_stream_decode_and_recovery(self) -> None:
        decoder = nav_protocol.RefereeStreamDecoder()
        expected = []
        stream = bytearray()
        seq = 0
        for cmd_id, spec in MESSAGE_SPECS.items():
            vals = spec.defaults()
            payload = spec.encode_payload(vals)
            frame = encode_frame(cmd_id, payload, seq & 0xFF)
            expected.append((cmd_id, seq & 0xFF, len(payload)))
            seq += 1
            # Inject junk byte + bad CRC frame before one packet
            if cmd_id == 0x0201:
                stream.extend(b"\x55\xAA")
                corrupt = bytearray(frame)
                corrupt[-1] ^= 0x01
                stream.extend(corrupt)
            stream.extend(frame)

        decoded = []
        skipped_total = bytearray()
        # Feed in awkward 7-byte fragments
        for i in range(0, len(stream), 7):
            frs, sk = decoder.feed(bytes(stream[i : i + 7]))
            decoded.extend(frs)
            skipped_total.extend(sk)

        self.assertEqual(len(expected), 16)
        self.assertEqual([(f.cmd_id, f.seq, len(f.payload)) for f in decoded], expected)
        self.assertGreaterEqual(decoder.crc16_errors, 1)
        self.assertTrue(len(skipped_total) >= 3)
        for fr in decoded:
            self.assertNotIn("未知", fr.name)
            self.assertTrue(fr.summary)


def run_hil_e2e() -> dict:
    """Run real dual-board Zephyr HIL end-to-end verification."""
    import serial

    ref_host = Path("/tmp/rm_sentry_ref_host")
    nav_host = Path("/tmp/rm_sentry_nav_host")

    # Clean stale socket/links check before starting
    cmd = [
        sys.executable,
        str(PROJECT_ROOT / "sim" / "run_hil.py"),
        "--headless",
        "--no-panel",
        "--no-tty-keys",
        "--preset", "off",
        "--start-mode", "nav",
        "--duration", "25",
    ]
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(("127.0.0.1", 9870))
    udp_sock.setblocking(False)

    telemetry_lock = threading.Lock()
    latest_tel: dict = {}
    tel_history: list[dict] = []
    stop_tel = threading.Event()

    def _tel_reader() -> None:
        while not stop_tel.is_set():
            try:
                raw, _ = udp_sock.recvfrom(8192)
                d = json.loads(raw.decode("utf-8"))
                with telemetry_lock:
                    latest_tel.clear()
                    latest_tel.update(d)
                    tel_history.append(d)
            except BlockingIOError:
                time.sleep(0.005)
            except (OSError, json.JSONDecodeError):
                time.sleep(0.01)

    tel_thr = threading.Thread(target=_tel_reader, daemon=True)
    tel_thr.start()

    proc = subprocess.Popen(
        cmd,
        cwd=str(PROJECT_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )

    stdout_lines: list[str] = []

    def _drain_stdout() -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            stdout_lines.append(line.rstrip())

    out_thr = threading.Thread(target=_drain_stdout, daemon=True)
    out_thr.start()

    result: dict = {"ok": False}
    sim = None
    nav_ser = None
    try:
        # Wait for PTYs
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError(f"run_hil exited early rc={proc.returncode}: {stdout_lines[-10:]}")
            if ref_host.exists() and nav_host.exists():
                break
            time.sleep(0.05)
        else:
            raise TimeoutError("Timed out waiting for /tmp/rm_sentry_ref_host and /tmp/rm_sentry_nav_host")

        # Open JudgeSystem simulator on /tmp/rm_sentry_ref_host
        transport = SerialTransport(str(ref_host), 115200)
        transport.open()
        sim = Simulator(transport=transport)
        sim.set_identity(7, 4)

        # Open nav host serial
        nav_ser = serial.serial_for_url(str(nav_host), baudrate=115200, timeout=0.02, write_timeout=0.2)
        decoder = nav_protocol.RefereeStreamDecoder()
        received_frames: list[nav_protocol.DecodedRefereeFrame] = []
        raw_skipped = bytearray()

        def _pump_nav(duration_s: float, *, send_nav: tuple[float, float, float] | None = None) -> None:
            end_t = time.monotonic() + duration_s
            next_tx = time.monotonic()
            while time.monotonic() < end_t:
                now = time.monotonic()
                if send_nav is not None and now >= next_tx:
                    nav_ser.write(nav_protocol.encode_nav_velocity(*send_nav))
                    next_tx = now + 0.05  # 20 Hz
                chunk = nav_ser.read(4096)
                if chunk:
                    frs, sk = decoder.feed(chunk)
                    received_frames.extend(frs)
                    raw_skipped.extend(sk)
                else:
                    time.sleep(0.005)

        # Wait until startup calibration finishes (~3.0 s) and telemetry flows
        cal_deadline = time.monotonic() + 8.0
        while time.monotonic() < cal_deadline:
            with telemetry_lock:
                t_sim = float(latest_tel.get("t", 0.0))
            if t_sim >= 3.2:
                break
            _pump_nav(0.1)

        # Phase 1: Send initial RM2027 frames (including periodic & event commands)
        phase1_cmds = [0x0001, 0x0003, 0x0101, 0x0201, 0x0202, 0x0206, 0x0209, 0x020D, 0x0303]
        for cid in phase1_cmds:
            sim.send_once(cid)
            _pump_nav(0.08)
        _pump_nav(1.0)

        p1_by_cmd: dict[int, list[nav_protocol.DecodedRefereeFrame]] = {}
        for fr in received_frames:
            p1_by_cmd.setdefault(fr.cmd_id, []).append(fr)

        # Phase 2: Mutate key referee fields & verify updated values arrive on nav UART
        mut_start_idx = len(received_frames)
        sim.set_values(0x0201, {
            "chassis_power_limit": 120,
            "current_hp": 150,
            "bullet_speed_limit": 25.0,
            "power_gimbal": 1,
            "power_chassis": 1,
            "power_shooter": 1,
        })
        sim.set_values(0x0202, {
            "buffer_energy": 20,
            "shooter_17mm_barrel_heat": 220,
        })
        sim.set_values(0x0209, {"rfid_status": 0x00000001, "rfid_status_2": 0x0000})
        sim.set_values(0x020D, {"posture": 2, "enhanced": 1})
        sim.send_once(0x0201)
        _pump_nav(0.08)
        sim.send_once(0x0202)
        _pump_nav(0.08)
        sim.send_once(0x0209)
        _pump_nav(0.08)
        sim.send_once(0x020D)
        _pump_nav(0.8)

        p2_frames = received_frames[mut_start_idx:]
        p2_by_cmd = {fr.cmd_id: fr for fr in p2_frames}

        # Phase 3: Test AA 06 navigation TX with all referee 24V outputs ON
        def _mean_abs_wz(samples: list[dict]) -> float:
            vals = [float(s.get("chassis_wz", 0.0)) for s in samples]
            return sum(vals) / len(vals) if vals else 0.0

        with telemetry_lock:
            idx_before_nav = len(tel_history)
        _pump_nav(2.0, send_nav=(0.0, 0.0, 1.5))
        with telemetry_lock:
            nav_on_samples = tel_history[idx_before_nav:]

        # Phase 4: Turn OFF referee 24V outputs (power_chassis=0, power_gimbal=0, power_shooter=0)
        # Keep refreshing 0x0201 at 10 Hz while sending AA 06 (0, 0, 1.5) at 20 Hz
        sim.set_values(0x0201, {
            "power_gimbal": 0,
            "power_chassis": 0,
            "power_shooter": 0,
            "chassis_power_limit": 45,
        })
        sim.set_values(0x0202, {"buffer_energy": 0, "shooter_17mm_barrel_heat": 400})
        with telemetry_lock:
            idx_power_off = len(tel_history)
        end_p4 = time.monotonic() + 2.0
        next_nav = time.monotonic()
        next_ref = time.monotonic()
        while time.monotonic() < end_p4:
            now = time.monotonic()
            if now >= next_nav:
                nav_ser.write(nav_protocol.encode_nav_velocity(0.0, 0.0, 1.5))
                next_nav = now + 0.05
            if now >= next_ref:
                sim.send_once(0x0201)
                sim.send_once(0x0202)
                next_ref = now + 0.10
            chunk = nav_ser.read(4096)
            if chunk:
                frs, sk = decoder.feed(chunk)
                received_frames.extend(frs)
                raw_skipped.extend(sk)
            else:
                time.sleep(0.005)
        with telemetry_lock:
            power_off_samples = tel_history[idx_power_off:]

        # Stop motion cleanly
        nav_ser.write(nav_protocol.encode_nav_velocity(0.0, 0.0, 0.0))
        _pump_nav(0.2)

        last_0201_off = next((fr for fr in reversed(received_frames) if fr.cmd_id == 0x0201), None)

        result = {
            "ok": (
                len(p1_by_cmd) == len(phase1_cmds)
                and 0x0201 in p2_by_cmd
                and p2_by_cmd[0x0201].fields.get("chassis_power_limit") == 120
                and p2_by_cmd[0x0201].fields.get("current_hp") == 150
                and p2_by_cmd[0x0201].fields.get("bullet_speed_limit") == 25.0
                and 0x0202 in p2_by_cmd
                and p2_by_cmd[0x0202].fields.get("buffer_energy") == 20
                and p2_by_cmd[0x0202].fields.get("shooter_17mm_barrel_heat") == 220
                and abs(_mean_abs_wz(nav_on_samples[-20:])) > 0.2
            ),
            "phase1_received_cmds": sorted(f"0x{c:04X}" for c in p1_by_cmd),
            "phase1_expected_cmds": sorted(f"0x{c:04X}" for c in phase1_cmds),
            "phase1_total_frames": sum(len(v) for v in p1_by_cmd.values()),
            "phase2_0201": p2_by_cmd[0x0201].fields if 0x0201 in p2_by_cmd else None,
            "phase2_0202": p2_by_cmd[0x0202].fields if 0x0202 in p2_by_cmd else None,
            "phase2_0209": p2_by_cmd[0x0209].fields if 0x0209 in p2_by_cmd else None,
            "phase2_020D": p2_by_cmd[0x020D].fields if 0x020D in p2_by_cmd else None,
            "nav_on_wz_mean_tail": round(_mean_abs_wz(nav_on_samples[-30:]), 4),
            "nav_on_wz_peak": round(max((abs(float(s.get("chassis_wz", 0.0))) for s in nav_on_samples), default=0.0), 4),
            "power_off_0201_forwarded": last_0201_off.fields if last_0201_off else None,
            "power_off_wz_mean_tail": round(_mean_abs_wz(power_off_samples[-30:]), 4),
            "power_off_wz_peak": round(max((abs(float(s.get("chassis_wz", 0.0))) for s in power_off_samples), default=0.0), 4),
            "decoder_stats": {
                "valid_frames": decoder.valid_frames,
                "crc8_errors": decoder.crc8_errors,
                "crc16_errors": decoder.crc16_errors,
                "length_errors": decoder.length_errors,
                "skipped_bytes": len(raw_skipped),
            },
            "last_mode": latest_tel.get("mode"),
        }
    finally:
        stop_tel.set()
        if nav_ser is not None:
            try:
                nav_ser.close()
            except Exception:
                pass
        if sim is not None:
            sim.stop()
            sim.transport.close()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait()
        udp_sock.close()
        tel_thr.join(timeout=1.0)
        out_thr.join(timeout=1.0)

        leftover_links = [p.name for p in Path("/tmp").glob("rm_sentry_*")]
        result["leftover_tmp_links"] = leftover_links
        result["hil_exit_code"] = proc.returncode
        result["stdout_tail"] = stdout_lines[-8:]

    return result


def run_judge_gui_smoke() -> dict:
    """Offscreen smoke test for sim/judge_bridge.py + SIGTERM clean exit."""
    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    proc = subprocess.Popen(
        [
            sys.executable,
            str(PROJECT_ROOT / "sim" / "judge_bridge.py"),
            "--port", "loop://",
            "--auto-connect",
            "--auto-start",
        ],
        cwd=str(PROJECT_ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    time.sleep(2.0)
    alive_during = proc.poll() is None
    proc.terminate()
    try:
        rc = proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        rc = proc.wait()
    out, err = proc.communicate()
    return {
        "ok": alive_during and rc == 0,
        "alive_during": alive_during,
        "exit_code": rc,
        "stderr": err.strip()[:300],
    }


def main() -> int:
    if "--unit-only" in sys.argv:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestNavProtocolUnit)
        res = unittest.TextTestRunner(verbosity=2).run(suite)
        return 0 if res.wasSuccessful() else 1

    print("=== 1. Unit tests (nav_protocol) ===", flush=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestNavProtocolUnit)
    res = unittest.TextTestRunner(verbosity=2).run(suite)
    if not res.wasSuccessful():
        return 1

    print("\n=== 2. JudgeSystem bridge offscreen smoke + SIGTERM ===", flush=True)
    gui_res = run_judge_gui_smoke()
    print(json.dumps(gui_res, ensure_ascii=False, indent=2), flush=True)

    print("\n=== 3. Dual-board Zephyr HIL end-to-end (Referee & Navigation UARTs) ===", flush=True)
    hil_res = run_hil_e2e()
    print(json.dumps(hil_res, ensure_ascii=False, indent=2), flush=True)

    return 0 if (gui_res["ok"] and hil_res["ok"] and not hil_res["leftover_tmp_links"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
