#!/usr/bin/env python3
"""MAVLink VIO injector and EKF external-nav test harness for ArduPilot SITL.

Consumes ground-truth JSON from the PyBullet backend over UDP (default
127.0.0.1:9010) and injects VISION_POSITION_ESTIMATE plus
VISION_SPEED_ESTIMATE into ArduPilot over MAVLink (default
tcp:127.0.0.1:5760) at 25 Hz.  Optionally acts as the GCS for the run:
GUIDED, arm, takeoff, position hold, and a CSV of EKF LOCAL_POSITION_NED
versus the backend truth.

Configuration requirements are documented in spike/VIO-DESIGN.md and
spike/vio.parm.  Nothing here starts SITL or the physics backend.

Static checks: python3 -m py_compile spike/vio_inject.py
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import os
import random
import socket
import sys
import threading
import time
from collections import deque
from typing import NamedTuple

# VISION_POSITION_ESTIMATE carries covariance/reset_counter only in the
# MAVLink 2 dialect; without this pymavlink exposes the 7-field v1 signature.
os.environ.setdefault("MAVLINK20", "1")

try:
    from pymavlink import mavutil
except ImportError as exc:  # pragma: no cover - environment check
    raise SystemExit(
        "pymavlink is required: %s (use the repo venv, e.g. .venv/bin/python)" % exc
    ) from exc

MAV = mavutil.mavlink

# Copter custom mode numbers (ArduCopter/mode.h, Mode::Number)
COPTER_MODE_GUIDED = 4
COPTER_MODE_RTL = 6

# SET_POSITION_TARGET_LOCAL_NED type_mask: ignore velocity, accel, yaw, yaw rate
# (MAVLINK_SET_POS_TYPE_MASK_* bits 3..10 set, bits 0..2 clear = use position)
POSITION_ONLY_MASK = 0x0FF8

# Indices of the diagonal we fill in the 21-element row-major upper triangle
# of the 6x6 pose covariance (x, y, z, roll, pitch, yaw).
POSE_COV_DIAG = (0, 6, 11, 15, 18, 20)
VEL_COV_DIAG = (0, 4, 8)

MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3


def mono_us() -> int:
    """Monotonic microseconds (the injector's own clock)."""
    return time.monotonic_ns() // 1000


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def fmt_vec(vec):
    return "(%.3f, %.3f, %.3f)" % vec


class TruthSample(NamedTuple):
    mono_us: int          # injector monotonic arrival time
    sim_time: float       # backend `timestamp` (simulation seconds)
    pos: tuple            # NED metres, relative to the physics spawn point
    att: tuple            # roll, pitch, yaw radians (NED)
    vel: tuple            # NED m/s


def _as_vec3(value, name):
    """Accept [x, y, z] or {"x": .., "y": .., "z": ..} and return a tuple."""
    if isinstance(value, dict):
        return (float(value["x"]), float(value["y"]), float(value["z"]))
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return (float(value[0]), float(value[1]), float(value[2]))
    raise ValueError("bad %s: %r" % (name, value))


class TruthReceiver:
    """Non-blocking UDP reader for the physics backend's ground-truth stream."""

    def __init__(self, host, port, verbose=False):
        self.verbose = verbose
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
        except OSError:
            pass
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.rx = 0
        self.bad = 0

    def drain(self):
        """Return every complete truth sample received since the last call."""
        out = []
        while True:
            try:
                data, _addr = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            for line in data.splitlines():
                line = line.strip()
                if not line:
                    continue
                try:
                    obj = json.loads(line)
                except ValueError:
                    self.bad += 1
                    if self.verbose and self.bad <= 5:
                        print("[vio] bad truth JSON: %r" % line[:120], flush=True)
                    continue
                try:
                    sample = TruthSample(
                        mono_us=mono_us(),
                        sim_time=float(obj["timestamp"]),
                        pos=_as_vec3(obj["position"], "position"),
                        att=_as_vec3(obj["attitude"], "attitude"),
                        vel=_as_vec3(obj["velocity"], "velocity"),
                    )
                except (KeyError, TypeError, ValueError):
                    self.bad += 1
                    continue
                self.rx += 1
                out.append(sample)
                if self.verbose and self.rx == 1:
                    print("[vio] first truth sample: sim_t=%.3f pos=%s att=%s vel=%s"
                          % (sample.sim_time, fmt_vec(sample.pos),
                             fmt_vec(sample.att), fmt_vec(sample.vel)), flush=True)
        return out


class TruthBuffer:
    """Time-ordered truth history used to interpolate truth at EKF timestamps."""

    def __init__(self, keep_s=6.0):
        self.keep_us = int(keep_s * 1e6)
        self._mono = []
        self._samples = []
        self.dropped = 0

    def add(self, sample):
        if self._mono and sample.mono_us <= self._mono[-1]:
            # Out-of-order datagram (very rare with a single UDP sender): keep
            # the newer sample and ignore the stale one rather than corrupt
            # the time ordering used by bisect.
            self.dropped += 1
            return
        self._mono.append(sample.mono_us)
        self._samples.append(sample)

    def prune(self, now_us):
        cut = now_us - self.keep_us
        n = bisect.bisect_left(self._mono, cut)
        if n > 0:
            del self._mono[:n]
            del self._samples[:n]

    def at(self, target_us, max_gap_us):
        """Linearly interpolate (pos, vel) at target_us, or None if unavailable."""
        if not self._mono:
            return None
        i = bisect.bisect_left(self._mono, target_us)
        if i <= 0 or i >= len(self._mono):
            # Allow a small extrapolation-free window at the edges.
            if i == 0:
                sample = self._samples[0]
                return (sample.pos, sample.vel) if abs(sample.mono_us - target_us) <= max_gap_us else None
            sample = self._samples[-1]
            return (sample.pos, sample.vel) if abs(sample.mono_us - target_us) <= max_gap_us else None
        t0 = self._mono[i - 1]
        t1 = self._mono[i]
        if t1 - t0 > max_gap_us or t1 - t0 <= 0:
            return None
        a = (target_us - t0) / float(t1 - t0)
        s0 = self._samples[i - 1]
        s1 = self._samples[i]
        pos = tuple(s0.pos[k] + a * (s1.pos[k] - s0.pos[k]) for k in range(3))
        vel = tuple(s0.vel[k] + a * (s1.vel[k] - s0.vel[k]) for k in range(3))
        return (pos, vel)

    def latest(self):
        return self._samples[-1] if self._samples else None


class ClockMapper:
    """Maps the injector's monotonic clock onto the autopilot boot clock.

    SYSTEM_TIME (time_boot_ms) from the autopilot gives ``ap_us - mono_us``.
    The maximum observed offset is used because every observation is biased
    low by the transport delay of the message that carried it.  Without any
    SYSTEM_TIME the offset stays zero and the raw injector uptime is used;
    ArduPilot's JitterCorrection then absorbs the constant base difference.
    """

    def __init__(self):
        self._candidates = deque(maxlen=64)
        self.source = "uptime"

    def observe(self, boot_ms, mono_now_us, source="SYSTEM_TIME"):
        self._candidates.append(int(boot_ms) * 1000 - int(mono_now_us))
        self.source = source

    @property
    def anchored(self):
        return bool(self._candidates)

    @property
    def offset_us(self):
        return max(self._candidates) if self._candidates else 0

    def ap_us(self, mono_sample_us=None):
        if mono_sample_us is None:
            mono_sample_us = mono_us()
        return mono_sample_us + self.offset_us

    def mono_from_ap_us(self, ap_time_us):
        return int(ap_time_us) - self.offset_us


class VioInjector:
    """Delay buffer + noise + MAVLink VISION_POSITION/SPEED_ESTIMATE sender."""

    def __init__(self, args, clock, link, log):
        self.clock = clock
        self.link = link
        self.log = log
        self.rate = float(args.rate)
        self.period_us = int(1e6 / self.rate)
        self.delay_us = int(round(args.delay_ms * 1000))
        self.pos_sigma = float(args.pos_sigma)
        self.att_sigma = float(args.att_sigma)
        self.vel_sigma = float(args.vel_sigma)
        self.send_velocity = not args.no_velocity
        self.rng = random.Random(args.seed)

        pos_var = self.pos_sigma ** 2
        att_var = self.att_sigma ** 2
        vel_var = self.vel_sigma ** 2
        self.pose_cov = [0.0] * 21
        for idx in POSE_COV_DIAG[:3]:
            self.pose_cov[idx] = pos_var
        for idx in POSE_COV_DIAG[3:]:
            self.pose_cov[idx] = att_var
        self.vel_cov = [0.0] * 9
        for idx in VEL_COV_DIAG:
            self.vel_cov[idx] = vel_var

        self._pending = deque()
        self.next_send_us = mono_us()
        self.active = True          # False while a dropout is being simulated
        self.reset_counter = 0
        self.sent = 0
        self.dropped_backlog = 0
        self.last_injected = None   # (mono_us, pos, att, vel) as actually sent
        self.last_reject_log = 0.0

    def push(self, sample):
        self._pending.append(sample)

    def _noisy(self, vec, sigma):
        if sigma <= 0.0:
            return vec
        return tuple(vec[k] + self.rng.gauss(0.0, sigma) for k in range(3))

    def maybe_send(self, now_us):
        """Emit at most one pose/velocity pair per 1/rate period."""
        if now_us < self.next_send_us:
            return
        self.next_send_us += self.period_us
        if now_us - self.next_send_us > 2 * self.period_us:
            # Fell behind (GIL/scheduler hiccup): resynchronise instead of
            # bursting a backlog of sends at the autopilot.
            self.next_send_us = now_us + self.period_us

        newest = None
        cutoff = now_us - self.delay_us
        while self._pending and self._pending[0].mono_us <= cutoff:
            newest = self._pending.popleft()
            self.dropped_backlog += 1
        if newest is None:
            return
        if not self.active:
            if now_us - self.last_reject_log > 1e6:
                self.last_reject_log = now_us
                self.log("VIO dropout active: truth sample held back")
            return
        self._send(newest)

    def _send(self, sample):
        pos = self._noisy(sample.pos, self.pos_sigma)
        att = self._noisy(sample.att, self.att_sigma)
        vel = self._noisy(sample.vel, self.vel_sigma)

        # VISO_DELAY_MS is subtracted by the EKF (AP_NavEKF3_Measurements.cpp
        # `timeStamp_ms -= delay_ms`).  Stamping the sample's own clock time
        # plus the buffer delay therefore fuses the sample at exactly the time
        # it was measured, and VISO_DELAY_MS sizes the EKF delay buffers.
        usec = self.clock.ap_us(sample.mono_us) + self.delay_us

        link = self.link
        with link.lock:
            link.mav.mav.vision_position_estimate_send(
                usec, pos[0], pos[1], pos[2],
                att[0], att[1], att[2],
                self.pose_cov, self.reset_counter,
            )
            if self.send_velocity:
                link.mav.mav.vision_speed_estimate_send(
                    usec, vel[0], vel[1], vel[2],
                    self.vel_cov, self.reset_counter,
                )
        self.sent += 1
        self.last_injected = (sample.mono_us, pos, att, vel)

    def bump_reset(self, reason):
        self.reset_counter = (self.reset_counter + 1) & 0xFF
        self.log("VIO reset_counter -> %d (%s)" % (self.reset_counter, reason))


class GcsLink:
    """Thin MAVLink link wrapper: reader thread owns recv, callers own send."""

    def __init__(self, url, sysid, compid, clock, log):
        self.url = url
        self.clock = clock
        self.log = log
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.mav = mavutil.mavlink_connection(
            url, source_system=sysid, source_component=compid, autoreconnect=False
        )
        self.target_system = 1
        self.target_component = 1
        self.target_resolved = False
        self.heartbeat = None
        self.last_hb_us = 0
        self.armed = False
        self.mode = None
        self.params = {}
        self.params_requested = set()
        self.origin = None          # GPS_GLOBAL_ORIGIN payload
        self.home = None            # HOME_POSITION payload
        self.local = None           # latest LOCAL_POSITION_NED
        self.ekf_flags = None
        self.statustexts = deque(maxlen=80)
        self.acks = deque(maxlen=80)
        self.rows = deque()         # raw LOCAL_POSITION_NED rows for the main thread
        self.error = None
        self._thread = None

    # ---------------------------------------------------------------- reader
    def start(self):
        self._thread = threading.Thread(target=self._reader, name="mav-reader", daemon=True)
        self._thread.start()

    def close(self):
        self.stop.set()
        try:
            self.mav.close()
        except Exception:
            pass

    def _reader(self):
        while not self.stop.is_set():
            try:
                msg = self.mav.recv_match(blocking=True, timeout=0.5)
            except Exception as exc:  # socket closed / protocol error
                if not self.stop.is_set():
                    self.error = str(exc)
                    self.log("MAVLink reader error: %s" % exc)
                return
            if msg is None:
                continue
            try:
                self._handle(msg)
            except Exception as exc:  # never kill the reader on a bad packet
                self.log("bad MAVLink message %s: %s" % (msg.get_type(), exc))

    def _handle(self, msg):
        kind = msg.get_type()
        now = mono_us()

        if kind == "BAD_DATA":
            return
        if kind == "HEARTBEAT":
            if msg.get_srcComponent() != 1:
                return  # ignore other components' heartbeats
            if not self.target_resolved:
                self.target_system = msg.get_srcSystem()
                self.target_component = msg.get_srcComponent()
                self.target_resolved = True
                self.log("heartbeat from system %d component %d" %
                         (self.target_system, self.target_component))
            self.heartbeat = msg
            self.last_hb_us = now
            self.armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mode = msg.custom_mode
            return

        if kind == "SYSTEM_TIME":
            self.clock.observe(msg.time_boot_ms, now)
            return
        if kind == "GPS_GLOBAL_ORIGIN":
            self.origin = msg
            return
        if kind == "HOME_POSITION":
            self.home = msg
            return
        if kind == "EKF_STATUS_REPORT":
            self.ekf_flags = msg.flags
            return
        if kind == "PARAM_VALUE":
            pid = msg.param_id
            if isinstance(pid, (bytes, bytearray)):
                pid = pid.decode("ascii", "ignore")
            pid = str(pid).rstrip("\x00")
            self.params[pid] = float(msg.param_value)
            return
        if kind == "STATUSTEXT":
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("ascii", "ignore")
            self.statustexts.append((now, str(text)))
            self.log("STATUSTEXT: %s" % text)
            return
        if kind == "COMMAND_ACK":
            self.acks.append((now, msg.command, msg.result))
            return
        if kind == "LOCAL_POSITION_NED":
            self.local = msg
            self.rows.append((
                now, int(msg.time_boot_ms),
                float(msg.x), float(msg.y), float(msg.z),
                float(msg.vx), float(msg.vy), float(msg.vz),
                self.armed, self.mode,
            ))

    # ---------------------------------------------------------------- sender
    def send_heartbeat(self):
        with self.lock:
            self.mav.mav.heartbeat_send(
                MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID,
                0, 0, MAV.MAV_STATE_ACTIVE,
            )

    def request_streams(self):
        streams = (
            (MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 25),
            (MAV.MAVLINK_MSG_ID_ATTITUDE, 10),
            (MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5),
            (MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2),
            (MAV.MAVLINK_MSG_ID_SYSTEM_TIME, 1),
            (MAV.MAVLINK_MSG_ID_HOME_POSITION, 1),
            (MAV.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN, 1),
        )
        with self.lock:
            for msg_id, hz in streams:
                self.mav.mav.command_long_send(
                    self.target_system, self.target_component,
                    MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    float(msg_id), float(int(1e6 / hz)), 0, 0, 0, 0, 0,
                )

    def request_param(self, name):
        if name in self.params_requested:
            return
        self.params_requested.add(name)
        with self.lock:
            self.mav.mav.param_request_read_send(
                self.target_system, self.target_component, name.encode("ascii"), -1
            )

    def set_mode(self, mode):
        with self.lock:
            self.mav.mav.set_mode_send(
                self.target_system, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, int(mode)
            )

    def arm(self, arm=True):
        with self.lock:
            self.mav.mav.command_long_send(
                self.target_system, self.target_component,
                MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0 if arm else 0.0, 0, 0, 0, 0, 0, 0,
            )

    def takeoff(self, alt_m):
        # Copter's handler requires MAV_FRAME_GLOBAL_RELATIVE_ALT and reads the
        # altitude from the COMMAND_INT z field (GCS_MAVLink_Copter.cpp).
        with self.lock:
            self.mav.mav.command_int_send(
                self.target_system, self.target_component,
                MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV.MAV_CMD_NAV_TAKEOFF,
                0, 0, 0, 0, 0, 0, 0, 0, float(alt_m),
            )

    def land(self):
        with self.lock:
            self.mav.mav.command_long_send(
                self.target_system, self.target_component,
                MAV.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0,
            )

    def set_ekf_source_set(self, set_number):
        """Select EKF source set; MAVLink uses 1=primary, 2=secondary, 3=tertiary."""
        if not set_number:
            return
        with self.lock:
            self.mav.mav.command_long_send(
                self.target_system, self.target_component,
                MAV.MAV_CMD_SET_EKF_SOURCE_SET, 0,
                float(set_number), 0, 0, 0, 0, 0, 0,
            )

    def position_target(self, north, east, down):
        with self.lock:
            self.mav.mav.set_position_target_local_ned_send(
                int((self.clock.ap_us() // 1000) & 0xFFFFFFFF),
                self.target_system, self.target_component,
                MAV.MAV_FRAME_LOCAL_NED, POSITION_ONLY_MASK,
                float(north), float(east), float(down),
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            )

    def set_origin(self, lat_deg, lon_deg, alt_m):
        with self.lock:
            self.mav.mav.set_gps_global_origin_send(
                self.target_system,
                int(round(lat_deg * 1e7)), int(round(lon_deg * 1e7)),
                int(round(alt_m * 1000)),
            )


class CsvLogger:
    HEADER = [
        "t_wall_s", "ap_boot_ms", "phase", "mode", "armed", "vio_on",
        "ekf_n", "ekf_e", "ekf_d", "ekf_vn", "ekf_ve", "ekf_vd",
        "truth_n", "truth_e", "truth_d", "truth_vn", "truth_ve", "truth_vd",
        "err_n", "err_e", "err_d", "err_3d", "err_h",
        "inj_n", "inj_e", "inj_d", "inj_age_ms", "ap_sample_age_ms",
    ]

    def __init__(self, path):
        self.path = path
        parent = os.path.dirname(os.path.abspath(path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        self._fh = open(path, "w", newline="")
        self._writer = csv.writer(self._fh)
        self._writer.writerow(self.HEADER)
        self.rows = 0

    def write(self, row):
        self._writer.writerow(row)
        self.rows += 1

    def close(self):
        try:
            self._fh.flush()
            self._fh.close()
        except Exception:
            pass


class Mission:
    """GCS state machine: wait, GUIDED, arm, takeoff, hold, finish."""

    def __init__(self, args, link, injector, clock, truth, log):
        self.args = args
        self.link = link
        self.injector = injector
        self.clock = clock
        self.truth = truth
        self.log = log
        self.state = "WAIT_HB"
        self.state_since = mono_us()
        self.t_takeoff = None
        self.t_hold = None
        self.dropouts = parse_dropouts(args.dropout)
        self.vio_was_on = True
        self.origin_sent_at = None
        self.origin_attempts = 0
        self._last_origin_us = 0
        self.audit_done = False
        self.audit_deadline_us = None
        self.done = False
        self.failed = None
        self.target = (args.hold_n, args.hold_e, -abs(args.alt))
        self._last_cmd_us = 0
        self._last_hb_send_us = 0

    # ---------------------------------------------------------------- helpers
    def _enter(self, state, now):
        self.state = state
        self.state_since = now
        self._last_cmd_us = 0      # first command of the new state goes out at once
        if state == "HOLD" and self.args.fallback_source_set:
            self.link.set_ekf_source_set(self.args.primary_source_set)
        self.log("state -> %s" % state)

    def _timeout(self, now, seconds):
        return (now - self.state_since) > seconds * 1e6

    def _link_alive(self, now):
        return (now - self.link.last_hb_us) < 5e6

    def _vio_enabled(self, t_rel):
        for start, duration in self.dropouts:
            if start <= t_rel < start + duration:
                return False
        return True

    def _audit_params(self, now):
        if self.audit_done:
            return
        if self.args.param_audit == "off":
            self.audit_done = True
            return
        if self.audit_deadline_us is None:
            self.audit_deadline_us = now + 5e6
        expected = {
            "VISO_TYPE": 1,
            "VISO_ORIENT": 0,
            "VISO_POS_X": 0,
            "VISO_POS_Y": 0,
            "VISO_POS_Z": 0,
            "VISO_SCALE": 1,
            "VISO_QUAL_MIN": 0,
            "AHRS_EKF_TYPE": 3,
            "EK3_ENABLE": 1,
            "EK3_SRC1_POSXY": 6,
            "EK3_SRC1_VELXY": 6,
            "EK3_SRC1_POSZ": 6,
            "EK3_SRC1_VELZ": 6,
            "EK3_SRC1_YAW": 6,
        }
        params = self.link.params
        missing = [k for k in expected if k not in params]
        if "VISO_DELAY_MS" not in params:
            missing.append("VISO_DELAY_MS")
        if missing and now < self.audit_deadline_us:
            return
        self.audit_done = True

        hard_fail = []
        warn = []
        self.log("--- parameter audit ---")
        for name, want in expected.items():
            got = params.get(name)
            if got is None:
                hard_fail.append("%s missing" % name)
                self.log("  %-16s WANT %-6s GOT <no answer>" % (name, want))
                continue
            ok = abs(float(got) - float(want)) < 1e-3
            if name == "EK3_SRC1_VELXY" and int(round(float(got))) in (5, 6):
                # 5 = flow velocity (set in vio_flow.parm), 6 = VIO velocity.
                ok = True
            if not ok:
                hard_fail.append("%s=%g (want %g)" % (name, got, want))
            self.log("  %-16s WANT %-6s GOT %-8g %s" % (name, want, got, "ok" if ok else "MISMATCH"))

        delay_param = params.get("VISO_DELAY_MS")
        if delay_param is None:
            hard_fail.append("VISO_DELAY_MS missing")
        elif abs(delay_param - self.args.delay_ms) > 0.5:
            hard_fail.append("VISO_DELAY_MS=%g but --delay-ms=%g" % (delay_param, self.args.delay_ms))

        # Noise floors: ArduPilot raises the reported error to these minima.
        pos_err = math.sqrt(3.0) * self.args.pos_sigma
        vel_err = self.args.vel_sigma
        yaw_err = math.sqrt(3.0) * self.args.att_sigma
        for name, need in (("VISO_POS_M_NSE", pos_err),
                           ("VISO_VEL_M_NSE", vel_err),
                           ("VISO_YAW_M_NSE", yaw_err)):
            got = params.get(name)
            if got is None:
                continue
            if got > need + 1e-6:
                warn.append("%s=%g floors the injected noise (%g)" % (name, got, need))

        for name in ("EK3_SRC_OPTIONS", "GPS1_TYPE", "EK3_PRIMARY", "EK3_GLITCH_RAD"):
            if name in params:
                self.log("  %-16s (info) %g" % (name, params[name]))

        for text in warn:
            self.log("  WARN %s" % text)
        self.log("--- end parameter audit (%d hard failures) ---" % len(hard_fail))
        self.log("clock source: %s (offset %+d us)" % (self.clock.source, self.clock.offset_us))

        if hard_fail and self.args.param_audit == "strict":
            self.failed = "parameter audit failed: " + "; ".join(hard_fail)
            self.done = True

    # ------------------------------------------------------------------ step
    def step(self, now):
        if self.done:
            return

        if not self._link_alive(now) and self.state not in ("WAIT_HB", "DONE"):
            if (now - self.state_since) > 5e6:
                self.failed = "lost autopilot heartbeat"
                self.done = True
                return

        if self.state == "WAIT_HB":
            if self.link.last_hb_us and self._link_alive(now):
                self.link.request_streams()
                for name in ("VISO_TYPE", "VISO_DELAY_MS", "VISO_ORIENT",
                             "VISO_POS_X", "VISO_POS_Y", "VISO_POS_Z", "VISO_SCALE",
                             "VISO_QUAL_MIN", "VISO_POS_M_NSE", "VISO_VEL_M_NSE",
                             "VISO_YAW_M_NSE", "AHRS_EKF_TYPE", "EK3_ENABLE",
                             "EK3_PRIMARY", "EK3_SRC_OPTIONS", "EK3_GLITCH_RAD",
                             "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ",
                             "EK3_SRC1_VELZ", "EK3_SRC1_YAW", "GPS1_TYPE"):
                    self.link.request_param(name)
                self._enter("WAIT_READY", now)
            return

        if self.state == "WAIT_READY":
            if not self.audit_done:
                self._audit_params(now)
            if self.state == "DONE" or self.done:
                return
            if self.args.param_audit == "strict" and not self.audit_done:
                # Hold the mission until the strict audit has run (up to 5 s)
                return

            if (self.args.send_origin == "always"
                    and self.origin_attempts < 3
                    and now - self._last_origin_us > 1e6):
                self._send_origin(now)
            elif (self.args.send_origin == "auto"
                  and self.link.origin is None
                  and self.origin_attempts < 3
                  and now - self._last_origin_us > 1e6
                  and (now - self.state_since) > 20e6):
                self._send_origin(now)

            ready = (
                self.injector.sent >= 10
                and self.link.local is not None
                and self.link.home is not None
            )
            if self.args.no_fly:
                # Pure injection run: the CSV and the stream are the deliverable,
                # so a home position is not required.
                ready = self.injector.sent >= 10
            if self.args.require_ekf_pos and self.link.ekf_flags is not None and not self.args.no_fly:
                ready = ready and bool(self.link.ekf_flags & MAV.EKF_POS_HORIZ_ABS)

            if ready:
                if self.args.no_fly:
                    self.t_takeoff = now
                    self.t_hold = now
                    self._enter("HOLD", now)
                else:
                    self._enter("SET_MODE", now)
                return

            if self._timeout(now, self.args.ready_timeout):
                self.failed = (
                    "not ready after %ss: vio_sent=%d origin=%s home=%s local=%s ekf_flags=%s"
                    % (self.args.ready_timeout, self.injector.sent,
                       self.link.origin is not None, self.link.home is not None,
                       self.link.local is not None, self.link.ekf_flags)
                )
                self.done = True
            return

        if self.state == "SET_MODE":
            if self.link.mode == COPTER_MODE_GUIDED:
                self._enter("ARM", now)
                return
            if now - self._last_cmd_us > 1e6:
                self._last_cmd_us = now
                self.link.set_mode(COPTER_MODE_GUIDED)
            if self._timeout(now, 15):
                self.failed = "could not enter GUIDED (mode=%s)" % self.link.mode
                self.done = True
            return

        if self.state == "ARM":
            if self.link.armed:
                self._enter("TAKEOFF", now)
                return
            if now - self._last_cmd_us > 2e6:
                self._last_cmd_us = now
                self.link.arm(True)
            if self._timeout(now, self.args.arm_timeout):
                self.failed = "arm failed (see STATUSTEXT above)"
                self.done = True
            return

        if self.state == "TAKEOFF":
            if now - self._last_cmd_us > 1e6:
                self._last_cmd_us = now
                self.link.takeoff(self.args.alt)
            local = self.link.local
            if local is not None and -local.z >= (self.args.alt - 0.3):
                self.t_takeoff = now
                self.t_hold = now
                self.log("takeoff complete at %.2f m" % (-local.z))
                self._enter("HOLD", now)
                return
            if self._timeout(now, self.args.takeoff_timeout):
                self.failed = "takeoff did not reach %.2f m" % self.args.alt
                self.done = True
            return

        if self.state == "HOLD":
            if now - self._last_cmd_us > 250000:
                self._last_cmd_us = now
                if not self.args.no_fly:
                    self.link.position_target(*self.target)

            t_rel = (now - self.t_hold) / 1e6
            want_vio = self._vio_enabled(t_rel)
            if want_vio != self.vio_was_on:
                self.vio_was_on = want_vio
                self.injector.active = want_vio
                if want_vio:
                    self.link.set_ekf_source_set(self.args.primary_source_set)
                    self.injector.bump_reset("VIO resumed after dropout")
                    self.log("VIO dropout ended at t+%.2fs" % t_rel)
                else:
                    self.link.set_ekf_source_set(self.args.fallback_source_set)
                    self.log("VIO dropout starts at t+%.2fs" % t_rel)

            if self.args.duration > 0 and t_rel >= self.args.duration:
                self._enter("END", now)
            return

        if self.state == "END":
            if self.args.end_action == "land" and not self.args.no_fly:
                self.link.land()
            elif self.args.end_action == "rtl" and not self.args.no_fly:
                self.link.set_mode(COPTER_MODE_RTL)
            self._enter("DONE", now)
            self.done = True

    def _send_origin(self, now):
        self.origin_attempts += 1
        self._last_origin_us = now
        self.log("sending SET_GPS_GLOBAL_ORIGIN %.7f, %.7f, %.1f m (attempt %d)" % (
            self.args.origin_lat, self.args.origin_lon, self.args.origin_alt,
            self.origin_attempts))
        self.link.set_origin(self.args.origin_lat, self.args.origin_lon, self.args.origin_alt)

    def send_heartbeat_if_due(self, now):
        if now - self._last_hb_send_us > 1e6:
            self._last_hb_send_us = now
            self.link.send_heartbeat()


def parse_dropouts(specs):
    out = []
    for spec in specs or []:
        try:
            start, duration = spec.split(":")
            out.append((float(start), float(duration)))
        except ValueError:
            raise SystemExit("bad --dropout %r, expected START:DURATION seconds" % spec)
    return out


class App:
    def __init__(self, args):
        self.args = args
        self.log = self._make_logger(args)
        self.clock = ClockMapper()
        self.truth = TruthBuffer()
        self.receiver = TruthReceiver(args.truth_bind, args.truth_port, args.verbose)
        self.link = GcsLink(args.connect, args.sysid, args.compid, self.clock, self.log)
        self.injector = VioInjector(args, self.clock, self.link, self.log)
        self.mission = Mission(args, self.link, self.injector, self.clock, self.truth, self.log)
        self.csv = None if args.no_csv else CsvLogger(args.csv)
        self._n_err = 0
        self._sum_err2 = 0.0
        self._sum_errh2 = 0.0
        self._max_err = 0.0

    @staticmethod
    def _make_logger(args):
        def log(msg):
            if args.quiet:
                return
            print("[vio] %s" % msg, flush=True)
        return log

    # --------------------------------------------------------------- logging
    def _row_from_local(self, raw):
        (recv_us, boot_ms, x, y, z, vx, vy, vz, armed, mode) = raw
        target_us = self.clock.mono_from_ap_us(boot_ms * 1000)
        truth = self.truth.at(target_us, self.args.max_truth_gap_ms * 1000)
        tpos = truth[0] if truth else None
        tvel = truth[1] if truth else None

        inj = self.injector.last_injected
        if inj is not None:
            inj_age_ms = (recv_us - inj[0]) / 1000.0
            inj_pos = inj[1]
        else:
            inj_age_ms = ""
            inj_pos = (None, None, None)

        if tpos is not None:
            err = tuple(xyz - tn for xyz, tn in zip((x, y, z), tpos))
            err_3d = math.sqrt(sum(e * e for e in err))
            err_h = math.hypot(err[0], err[1])
        else:
            err = (None, None, None)
            err_3d = ""
            err_h = ""

        def num(v):
            return "" if v is None else round(v, 6)

        return [
            round(recv_us / 1e6, 6), boot_ms, self.mission.state, mode, int(bool(armed)),
            int(bool(self.injector.active)),
            num(x), num(y), num(z), num(vx), num(vy), num(vz),
            num(tpos[0]) if tpos else "", num(tpos[1]) if tpos else "",
            num(tpos[2]) if tpos else "",
            num(tvel[0]) if tvel else "", num(tvel[1]) if tvel else "",
            num(tvel[2]) if tvel else "",
            num(err[0]), num(err[1]), num(err[2]), err_3d, err_h,
            num(inj_pos[0]), num(inj_pos[1]), num(inj_pos[2]),
            round(inj_age_ms, 3) if inj_age_ms != "" else "",
            round((recv_us - target_us) / 1000.0, 3),
        ]

    def _flush_rows(self):
        if self.csv is None:
            while self.link.rows:
                self.link.rows.popleft()
            return
        while self.link.rows:
            row = self._row_from_local(self.link.rows.popleft())
            self.csv.write(row)
            # row[21] = err_3d, row[22] = err_h
            if row[21] != "":
                self._n_err += 1
                self._sum_err2 += row[21] * row[21]
                self._sum_errh2 += row[22] * row[22]
                if row[21] > self._max_err:
                    self._max_err = row[21]

    # ------------------------------------------------------------------- run
    def run(self):
        self.log("connect %s sysid=%d compid=%d" % (self.args.connect, self.args.sysid, self.args.compid))
        self.link.start()
        self.log("truth udp %s:%d, VIO %s Hz, delay %s ms, noise pos=%.3f m att=%.3f rad vel=%.3f m/s"
                 % (self.args.truth_bind, self.args.truth_port, self.args.rate,
                    self.args.delay_ms, self.args.pos_sigma, self.args.att_sigma,
                    self.args.vel_sigma))
        tick_us = 5000
        next_tick = mono_us()
        last_stat_us = next_tick
        last_rx = 0
        try:
            while not self.mission.done:
                now = mono_us()
                if self.link.error and self.mission.state not in ("WAIT_HB", "DONE"):
                    self.mission.failed = "MAVLink link error: %s" % self.link.error
                    break

                samples = self.receiver.drain()
                for sample in samples:
                    self.truth.add(sample)
                    self.injector.push(sample)
                self.truth.prune(now)

                self.injector.maybe_send(now)
                self.mission.send_heartbeat_if_due(now)
                self.mission.step(now)
                self._flush_rows()

                if not self.args.quiet and now - last_stat_us >= 1e6:
                    span = (now - last_stat_us) / 1e6
                    self.log("truth %.0f Hz (%d pkt) | VIO sent %d | mode %s armed %d | %s"
                             % ((self.receiver.rx - last_rx) / span, self.receiver.rx,
                                self.injector.sent, self.link.mode, int(self.link.armed),
                                self.mission.state))
                    last_stat_us = now
                    last_rx = self.receiver.rx

                next_tick += tick_us
                if next_tick < now:
                    next_tick = now + tick_us
                sleep_s = (next_tick - mono_us()) / 1e6
                if sleep_s > 0:
                    time.sleep(sleep_s)
        except KeyboardInterrupt:
            self.log("interrupted")
        finally:
            self._flush_rows()
            self.link.close()
            if self.csv is not None:
                self.csv.close()

        self._report()
        return 0 if self.mission.failed is None else 1

    def _report(self):
        self.log("truth packets: rx=%d bad=%d dropped=%d" % (
            self.receiver.rx, self.receiver.bad, self.truth.dropped))
        self.log("VIO packets sent: %d (backlog decimated: %d), reset_counter=%d" % (
            self.injector.sent, self.injector.dropped_backlog, self.injector.reset_counter))
        if self.mission.failed:
            self.log("FAILED: %s" % self.mission.failed)
        else:
            self.log("finished in state %s" % self.mission.state)

        if self._n_err:
            self.log("EKF vs truth over %d samples: RMS 3D %.3f m, RMS horiz %.3f m, max 3D %.3f m"
                     % (self._n_err, math.sqrt(self._sum_err2 / self._n_err),
                        math.sqrt(self._sum_errh2 / self._n_err), self._max_err))
        if self.csv is not None:
            self.log("csv: %s (%d rows)" % (self.csv.path, self.csv.rows))

        if self.injector.sent and self.args.delay_ms > 0:
            self.log("reminder: VISO_DELAY_MS must equal --delay-ms (%g)" % self.args.delay_ms)


def build_arg_parser():
    ap = argparse.ArgumentParser(
        description="Inject PyBullet ground truth into ArduPilot SITL as VIO and "
                    "log EKF LOCAL_POSITION_NED versus truth.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--connect", default="tcp:127.0.0.1:5760",
                    help="pymavlink connection string to the autopilot")
    ap.add_argument("--sysid", type=int, default=250, help="MAVLink source system id")
    ap.add_argument("--compid", type=int, default=191, help="MAVLink source component id")

    ap.add_argument("--truth-bind", default="127.0.0.1", help="UDP bind address for truth JSON")
    ap.add_argument("--truth-port", type=int, default=9010, help="UDP port for truth JSON")
    ap.add_argument("--rate", type=float, default=25.0, help="VIO injection rate (Hz, max 50)")
    ap.add_argument("--delay-ms", type=float, default=0.0,
                    help="transport delay buffer (ms); must equal VISO_DELAY_MS")
    ap.add_argument("--pos-sigma", type=float, default=0.05, help="position noise sigma (m, per axis)")
    ap.add_argument("--att-sigma", type=float, default=0.02, help="attitude noise sigma (rad, per axis)")
    ap.add_argument("--vel-sigma", type=float, default=0.05, help="velocity noise sigma (m/s, per axis)")
    ap.add_argument("--seed", type=int, default=1, help="noise RNG seed")
    ap.add_argument("--no-velocity", action="store_true",
                    help="do not send VISION_SPEED_ESTIMATE (leaves EK3_SRC1_VEL* unsatisfied)")

    ap.add_argument("--alt", type=float, default=3.0, help="takeoff altitude above home (m)")
    ap.add_argument("--hold-n", type=float, default=5.0, help="hold target north (m)")
    ap.add_argument("--hold-e", type=float, default=0.0, help="hold target east (m)")
    ap.add_argument("--duration", type=float, default=60.0,
                    help="seconds to hold after takeoff (0 = until stopped)")
    ap.add_argument("--dropout", action="append", metavar="START:DURATION",
                    help="VIO dropout window relative to takeoff complete, repeatable")
    ap.add_argument("--fallback-source-set", type=int, default=2,
                    help="EKF source set used during VIO dropout (1..3, 0 disables)")
    ap.add_argument("--primary-source-set", type=int, default=1,
                    help="EKF source set used when VIO is active (1..3)")

    ap.add_argument("--no-fly", action="store_true",
                    help="stream VIO and log only; never set mode/arm/takeoff")
    ap.add_argument("--end-action", choices=("none", "land", "rtl"), default="none")
    ap.add_argument("--require-ekf-pos", action="store_true", default=True,
                    help="wait for EKF_POS_HORIZ_ABS before GUIDED")
    ap.add_argument("--no-require-ekf-pos", dest="require_ekf_pos", action="store_false")

    ap.add_argument("--send-origin", choices=("auto", "always", "never"), default="auto",
                    help="send SET_GPS_GLOBAL_ORIGIN if the EKF origin is not set")
    ap.add_argument("--origin-lat", type=float, default=-35.363261)
    ap.add_argument("--origin-lon", type=float, default=149.165230)
    ap.add_argument("--origin-alt", type=float, default=584.0)

    ap.add_argument("--ready-timeout", type=float, default=90.0)
    ap.add_argument("--arm-timeout", type=float, default=45.0)
    ap.add_argument("--takeoff-timeout", type=float, default=60.0)
    ap.add_argument("--max-truth-gap-ms", type=float, default=100.0,
                    help="max gap when interpolating truth onto EKF timestamps")

    ap.add_argument("--param-audit", choices=("warn", "strict", "off"), default="warn",
                    help="strict aborts on parameter mismatches")
    ap.add_argument("--csv", default=None, help="CSV output path")
    ap.add_argument("--no-csv", action="store_true", help="disable the CSV log")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--verbose", action="store_true")
    return ap


def default_csv_path():
    stamp = time.strftime("%Y%m%d_%H%M%S")
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(here, "out", "vio_%s.csv" % stamp)


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    if args.csv is None and not args.no_csv:
        args.csv = default_csv_path()
    if args.rate <= 0 or args.rate > 50:
        raise SystemExit("--rate must be in (0, 50]: the EKF rejects ext nav updates closer than 20 ms")
    if args.delay_ms < 0 or args.delay_ms > 250:
        raise SystemExit("--delay-ms must be within 0..250 (VISO_DELAY_MS range)")
    if args.param_audit == "off" and not args.quiet:
        print("[vio] warning: parameter audit disabled", flush=True)
    try:
        app = App(args)
    except OSError as exc:
        raise SystemExit(
            "failed to open %s or bind truth UDP %s:%d: %s"
            % (args.connect, args.truth_bind, args.truth_port, exc)
        ) from exc
    except Exception as exc:  # pymavlink connection errors
        raise SystemExit("failed to connect to %s: %s" % (args.connect, exc)) from exc
    return app.run()


if __name__ == "__main__":
    sys.exit(main())
