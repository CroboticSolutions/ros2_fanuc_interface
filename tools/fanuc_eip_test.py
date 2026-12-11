#!/usr/bin/env python3
"""EtherNet/IP connection and motion test tool for FANUC controllers.

Talks to the controller with CIP explicit messages (FANUC manual B-82854EN/04,
chapter 7, "Vendor specific register objects"):

    0x01  Identity object
    0x6B  numeric registers, read/written as DINT
    0x6C  numeric registers, read/written as REAL (V7.40 or later)
    0x7B  position registers, Cartesian representation (44 bytes)
    0x7C  position registers, joint representation (40 bytes)
    0x7D  current position, Cartesian (CURPOS)
    0x7E  current position, joint (CURJPOS)

Units are FANUC units everywhere: joints in degrees, positions in mm,
W/P/R in degrees. Joint values are FANUC joint values (J3 is not the URDF J3).

Subcommands: check, write, chase, step, seam, dump.  See tools/README.md.
"""

from __future__ import annotations

import argparse
import csv
import json
import logging
import math
import signal
import socket
import struct
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from pycomm3 import CIPDriver

# --------------------------------------------------------------------------
# CIP constants
# --------------------------------------------------------------------------

EIP_PORT = 44818

SVC_GET_ALL = 0x01
SVC_GET_SINGLE = 0x0E
SVC_SET_SINGLE = 0x10

CLS_IDENTITY = 0x01
CLS_REG_INT = 0x6B
CLS_REG_REAL = 0x6C
CLS_PR_CART = 0x7B
CLS_PR_JNT = 0x7C
CLS_CURPOS = 0x7D
CLS_CURJPOS = 0x7E

CIP_HINTS = {
    0x05: "class/instance unknown or index out of range "
    "(wrong motion group, or the object is not supported by this controller)",
    0x08: "service not supported (writes need V7.20P11+, real registers 0x6C need V7.40+)",
    0x14: "attribute not supported (register/PR index does not exist on this controller)",
}

# Identity product code -> position register header layout (manual tables 2.4(c), 2.4(d))
PRODUCT_LAYOUT = {2: "r30ib", 32: "r30ib", 4: "plus", 40: "plus"}

JNT_STRUCT = struct.Struct("<4s9f")  # header + 9 axes = 40 bytes
CART_STRUCT = struct.Struct("<4s6f4s3f")  # header + XYZWPR + turns/config + EXT[3] = 44 bytes
R30IB_PR_FRAMES_ACTIVE = bytes.fromhex("3f1f0000")  # PR header with UF/UT not set (pendant shows F)


class CipError(Exception):
    def __init__(self, what: str, status: int | None, message: str):
        self.what = what
        self.status = status
        hint = CIP_HINTS.get(status, "") if status is not None else ""
        code = f"general status 0x{status:02X}" if status is not None else "no CIP status"
        text = f"{what}: {code}: {message}"
        if hint:
            text += f"\n    hint: {hint}"
        super().__init__(text)


class Refused(Exception):
    """Raised when a requested action violates a limit or a precondition."""


# --------------------------------------------------------------------------
# Position structures
# --------------------------------------------------------------------------


def decode_header(raw: bytes, layout: str) -> tuple[int | None, int | None]:
    """Return (uf, ut) from the 4-byte PR header, or (None, None) if layout unknown.

    R-30iA/R-30iB: UF (1 byte), UT (1 byte), 2 reserved bytes. Checked on an R-30iB
                   V8.30 (2026-12-08): CURPOS with UF0/UT1 active reads 00 01 00 00, with
                   UF8/UT1 08 01 00 00. Header 3f1f0000 means "not set" (pendant shows F)
                   and is returned as (None, None).
    R-30iB Plus:   UFRAME (2 bytes), UTOOL (2 bytes).
    """
    if layout == "r30ib":
        if raw[:4] == R30IB_PR_FRAMES_ACTIVE:
            return None, None
        uf, ut, _ = struct.unpack("<BBH", raw)
        return uf, ut
    if layout == "plus":
        uf, ut = struct.unpack("<HH", raw)
        return uf, ut
    return None, None


@dataclass
class JointPos:
    header: bytes
    axes: list[float]  # 9 values, degrees

    @classmethod
    def unpack(cls, data: bytes) -> "JointPos":
        if len(data) < JNT_STRUCT.size:
            raise ValueError(f"joint position needs {JNT_STRUCT.size} bytes, got {len(data)}")
        header, *axes = JNT_STRUCT.unpack(data[: JNT_STRUCT.size])
        return cls(header, list(axes))

    def pack(self) -> bytes:
        return JNT_STRUCT.pack(self.header, *self.axes)

    def with_joints(self, j6: list[float]) -> "JointPos":
        return JointPos(self.header, list(j6[:6]) + self.axes[6:])

    @property
    def j(self) -> list[float]:
        return self.axes[:6]


@dataclass
class CartPos:
    header: bytes
    xyzwpr: list[float]  # mm, mm, mm, deg, deg, deg
    cfg: bytes  # turn numbers (3 x int8) + config bits (1 byte), copied verbatim
    ext: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])

    @classmethod
    def unpack(cls, data: bytes) -> "CartPos":
        if len(data) < CART_STRUCT.size:
            raise ValueError(f"Cartesian position needs {CART_STRUCT.size} bytes, got {len(data)}")
        v = CART_STRUCT.unpack(data[: CART_STRUCT.size])
        return cls(v[0], list(v[1:7]), v[7], list(v[8:11]))

    def pack(self) -> bytes:
        return CART_STRUCT.pack(self.header, *self.xyzwpr, self.cfg, *self.ext)

    def with_xyzwpr(self, xyzwpr: list[float]) -> "CartPos":
        """Same UF/UT, turns, config and extended axes, new X..R."""
        return CartPos(self.header, list(xyzwpr), self.cfg, list(self.ext))

    @property
    def turns(self) -> tuple[int, int, int]:
        return struct.unpack("<3b", self.cfg[:3])


def fmt_j(j: list[float]) -> str:
    return "  ".join(f"J{i + 1}={v:9.3f}" for i, v in enumerate(j[:6])) + "  [deg]"


def fmt_c(c: list[float]) -> str:
    names = "XYZWPR"
    return "  ".join(f"{n}={v:9.3f}" for n, v in zip(names, c)) + "  [mm, deg]"


# --------------------------------------------------------------------------
# CSV logging
# --------------------------------------------------------------------------


class CsvLog:
    COLUMNS = ["wall_time", "t_s", "op", "target", "kind"] + [f"v{i}" for i in range(1, 10)] + [
        "rtt_ms",
        "note",
    ]

    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._f = path.open("w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(self.COLUMNS)
        self._t0 = time.monotonic()

    def row(self, op: str, target: str, kind: str, values=(), rtt_ms: float | None = None, note=""):
        vals = list(values)[:9]
        vals += [""] * (9 - len(vals))
        self._w.writerow(
            [
                datetime.now().isoformat(timespec="microseconds"),
                f"{time.monotonic() - self._t0:.6f}",
                op,
                target,
                kind,
                *[f"{v:.6f}" if isinstance(v, float) else v for v in vals],
                "" if rtt_ms is None else f"{rtt_ms:.3f}",
                note,
            ]
        )
        self._f.flush()

    def close(self):
        self._f.close()


# --------------------------------------------------------------------------
# Controller client
# --------------------------------------------------------------------------


@dataclass
class Identity:
    vendor: int
    device_type: int
    product_code: int
    revision: str
    serial: int
    name: str


class Fanuc:
    def __init__(self, ip: str, group: int, layout: str, log: CsvLog):
        self.ip = ip
        self.group = group
        self.layout = layout  # "auto", "r30ib" or "plus"; resolved in connect()
        self.log = log
        self.drv: CIPDriver | None = None
        self.identity: Identity | None = None

    # -- connection --------------------------------------------------------

    def connect(self):
        t = time.monotonic()
        try:
            socket.create_connection((self.ip, EIP_PORT), timeout=3.0).close()
        except OSError as e:
            raise ConnectionError(
                f"no TCP connection to {self.ip}:{EIP_PORT} ({e}). Check the cable, that the PC is on "
                "the controller's subnet, that the controller answers ping, and that you are on the "
                "controller's EtherNet/IP port (not the welder's)."
            ) from e
        self.log.row("connect", f"{self.ip}:{EIP_PORT}", "tcp", rtt_ms=(time.monotonic() - t) * 1e3)
        self._open()
        self.identity = self.read_identity()
        if self.layout == "auto":
            self.layout = PRODUCT_LAYOUT.get(self.identity.product_code, "unknown")

    def _open(self):
        self.drv = CIPDriver(self.ip)
        self.drv.open()

    def reconnect(self):
        try:
            if self.drv is not None:
                self.drv.close()
        except Exception:
            pass
        self._open()

    def close(self):
        if self.drv is not None:
            try:
                self.drv.close()
            except Exception:
                pass

    def _msg(self, what: str, service: int, cls: int, inst: int, attr: int | None, data: bytes = b""):
        assert self.drv is not None
        t = time.monotonic()
        tag = self.drv.generic_message(
            service=bytes([service]),
            class_code=cls,
            instance=inst,
            attribute=b"" if attr is None else attr,
            request_data=data,
            data_type=None,
            name=what,
            connected=False,
            unconnected_send=False,
            route_path=False,
            return_response_packet=True,
        )
        rtt = (time.monotonic() - t) * 1e3
        resp = tag.value
        if tag.error:
            status = getattr(resp, "service_status", None)
            self.log.row("error", what, f"svc=0x{service:02X}", rtt_ms=rtt, note=str(tag.error))
            raise CipError(what, status, str(tag.error))
        return resp.value or b"", rtt

    # -- identity ----------------------------------------------------------

    def read_identity(self) -> Identity:
        data, rtt = self._msg("Identity", SVC_GET_ALL, CLS_IDENTITY, 1, None)
        vendor, dev, prod, rmaj, rmin, _status, serial = struct.unpack_from("<HHHBBHI", data, 0)
        nlen = data[14] if len(data) > 14 else 0
        name = data[15 : 15 + nlen].decode("ascii", "replace")
        ident = Identity(vendor, dev, prod, f"{rmaj}.{rmin}", serial, name)
        self.log.row("read", "Identity", "identity", [vendor, dev, prod], rtt, f"{name} rev {ident.revision}")
        return ident

    # -- numeric registers -------------------------------------------------

    def read_int(self, reg: int) -> int:
        data, rtt = self._msg(f"R[{reg}] int", SVC_GET_SINGLE, CLS_REG_INT, 1, reg)
        (v,) = struct.unpack_from("<i", data)
        self.log.row("read", f"R[{reg}]", "int", [v], rtt)
        return v

    def read_real(self, reg: int) -> float:
        data, rtt = self._msg(f"R[{reg}] real", SVC_GET_SINGLE, CLS_REG_REAL, 1, reg)
        (v,) = struct.unpack_from("<f", data)
        self.log.row("read", f"R[{reg}]", "real", [v], rtt)
        return v

    def write_int(self, reg: int, value: int):
        _, rtt = self._msg(f"R[{reg}]=int", SVC_SET_SINGLE, CLS_REG_INT, 1, reg, struct.pack("<i", value))
        self.log.row("write", f"R[{reg}]", "int", [value], rtt)

    def write_real(self, reg: int, value: float):
        _, rtt = self._msg(f"R[{reg}]=real", SVC_SET_SINGLE, CLS_REG_REAL, 1, reg, struct.pack("<f", value))
        self.log.row("write", f"R[{reg}]", "real", [float(value)], rtt)

    # -- position registers ------------------------------------------------

    def read_pr_joint(self, pr: int) -> JointPos:
        data, rtt = self._msg(f"PR[{pr}] joint", SVC_GET_SINGLE, CLS_PR_JNT, self.group, pr)
        p = JointPos.unpack(data)
        self.log.row("read", f"PR[{pr}]", "joint", p.axes, rtt, f"hdr={p.header.hex()}")
        return p

    def write_pr_joint(self, pr: int, p: JointPos):
        _, rtt = self._msg(f"PR[{pr}]=joint", SVC_SET_SINGLE, CLS_PR_JNT, self.group, pr, p.pack())
        self.log.row("write", f"PR[{pr}]", "joint", p.axes, rtt, f"hdr={p.header.hex()}")

    def read_pr_cart(self, pr: int) -> CartPos:
        data, rtt = self._msg(f"PR[{pr}] cart", SVC_GET_SINGLE, CLS_PR_CART, self.group, pr)
        p = CartPos.unpack(data)
        self.log.row("read", f"PR[{pr}]", "cart", p.xyzwpr + p.ext, rtt, f"hdr={p.header.hex()} cfg={p.cfg.hex()}")
        return p

    def write_pr_cart(self, pr: int, p: CartPos):
        _, rtt = self._msg(f"PR[{pr}]=cart", SVC_SET_SINGLE, CLS_PR_CART, self.group, pr, p.pack())
        self.log.row("write", f"PR[{pr}]", "cart", p.xyzwpr + p.ext, rtt, f"hdr={p.header.hex()} cfg={p.cfg.hex()}")

    # -- current position --------------------------------------------------

    def cur_joint(self) -> JointPos:
        data, rtt = self._msg("CURJPOS", SVC_GET_SINGLE, CLS_CURJPOS, self.group, 1)
        p = JointPos.unpack(data)
        self.log.row("read", "CURJPOS", "joint", p.axes, rtt)
        return p

    def cur_cart(self) -> CartPos:
        data, rtt = self._msg("CURPOS", SVC_GET_SINGLE, CLS_CURPOS, self.group, 1)
        p = CartPos.unpack(data)
        self.log.row("read", "CURPOS", "cart", p.xyzwpr + p.ext, rtt, f"hdr={p.header.hex()} cfg={p.cfg.hex()}")
        return p

    # -- display helpers ---------------------------------------------------

    def writable_cart(self, p: CartPos) -> CartPos:
        """Cartesian PR in a form this controller accepts for writing.

        An R-30iB (V8.30, 2026-12-08) refuses a Cartesian PR write (0x7B) whose header
        carries explicit UF/UT numbers, e.g. a copy of CURPOS: general status 0x03
        "Invalid value". Only the "not set" header 3f1f0000 is accepted; the PR then
        uses the UF/UT active when the TP program moves to it (its UFRAME_NUM/UTOOL_NUM
        lines). EXT is zeroed: CURPOS returns garbage there for a 6-axis group.
        Other layouts are returned unchanged.
        """
        if self.layout != "r30ib":
            return p
        return CartPos(R30IB_PR_FRAMES_ACTIVE, list(p.xyzwpr), p.cfg, [0.0, 0.0, 0.0])

    def frames(self, header: bytes) -> str:
        if self.layout == "r30ib" and header[:4] == R30IB_PR_FRAMES_ACTIVE:
            return "UF/UT not set (F: frames active in the TP program)"
        uf, ut = decode_header(header, self.layout)
        if uf is None:
            return f"UF/UT unknown (layout {self.layout}, header {header.hex()})"
        return f"UF={uf} UT={ut}"

    def describe_cart(self, p: CartPos) -> str:
        return f"{fmt_c(p.xyzwpr)}\n      {self.frames(p.header)}  turns={p.turns}  config=0x{p.cfg[3]:02X}"


# --------------------------------------------------------------------------
# Interaction and Ctrl+C handling
# --------------------------------------------------------------------------


def confirm(title: str, lines: list[str]) -> bool:
    print()
    print("=" * 78)
    print(title)
    print("-" * 78)
    for line in lines:
        print(line)
    print("=" * 78)
    try:
        answer = input('Type "yes" to continue, anything else aborts: ')
    except EOFError:
        return False
    return answer.strip() == "yes"


class StopRequest:
    """First Ctrl+C sets .stop so loops can exit between CIP messages
    (never in the middle of one); a second Ctrl+C raises KeyboardInterrupt."""

    def __init__(self):
        self.stop = False
        self._prev = None

    def _handler(self, signum, frame):
        if self.stop:
            raise KeyboardInterrupt
        self.stop = True
        print("\n[Ctrl+C] stopping after the current message (press again to force)...", flush=True)

    def __enter__(self):
        self._prev = signal.signal(signal.SIGINT, self._handler)
        return self

    def __exit__(self, *exc):
        signal.signal(signal.SIGINT, self._prev)
        return False

    def sleep(self, seconds: float):
        end = time.monotonic() + seconds
        while not self.stop:
            remaining = end - time.monotonic()
            if remaining <= 0:
                return
            time.sleep(min(remaining, 0.01))


def safe_write_int(rb: Fanuc, reg: int, value: int) -> bool:
    """Write a flag during cleanup; reconnect once if the session broke."""
    for attempt in range(2):
        try:
            rb.write_int(reg, value)
            print(f"R[{reg}] = {value} written.")
            return True
        except Exception as e:  # noqa: BLE001 - cleanup must not raise
            print(f"!! could not write R[{reg}] = {value} (attempt {attempt + 1}): {e}")
            try:
                rb.reconnect()
            except Exception as e2:  # noqa: BLE001
                print(f"!! reconnect failed: {e2}")
    print(f"!! R[{reg}] may still be set. Set R[{reg}]={value} on the pendant NOW.")
    return False


def check_index(name: str, value: int):
    if value < 1:
        raise Refused(f"{name} must be >= 1, got {value}")


# --------------------------------------------------------------------------
# Modes
# --------------------------------------------------------------------------


def mode_check(rb: Fanuc, a) -> int:
    check_index("--reg", a.reg)
    check_index("--pr", a.pr)
    failures = 0
    ident = rb.identity
    print(f"Connected to {rb.ip}:{EIP_PORT}")
    print(f"  product name : {ident.name}")
    print(f"  revision     : {ident.revision}")
    print(f"  vendor/device/product code : {ident.vendor}/{ident.device_type}/{ident.product_code}")
    print(f"  serial       : {ident.serial}")
    print(f"  PR header layout : {rb.layout}" + ("  (set --controller)" if rb.layout == "unknown" else ""))

    def attempt(label, fn):
        nonlocal failures
        try:
            print(f"{label:16s}: {fn()}")
        except CipError as e:
            failures += 1
            print(f"{label:16s}: FAILED  {e}")

    attempt(f"R[{a.reg}] as int", lambda: rb.read_int(a.reg))
    attempt(f"R[{a.reg}] as real", lambda: f"{rb.read_real(a.reg):.4f}")

    def pr_joint():
        p = rb.read_pr_joint(a.pr)
        return f"{fmt_j(p.j)}  {rb.frames(p.header)}"

    attempt(f"PR[{a.pr}] joint", pr_joint)
    attempt(f"PR[{a.pr}] cart", lambda: rb.describe_cart(rb.read_pr_cart(a.pr)))
    attempt("CURJPOS", lambda: fmt_j(rb.cur_joint().j))
    attempt("CURPOS", lambda: rb.describe_cart(rb.cur_cart()))

    print("\nNo values were written.")
    if failures:
        print(f"{failures} read(s) failed, see the CIP status above.")
    return 1 if failures else 0


def mode_write(rb: Fanuc, a) -> int:
    check_index("--reg", a.reg)
    check_index("--pr", a.pr)
    value = 42.5 if a.real else 4242
    joints = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]

    old_pr = rb.read_pr_joint(a.pr)
    new_pr = old_pr.with_joints(joints)

    lines = [
        f"Controller {rb.identity.name} at {rb.ip}. Nothing will move.",
        "",
        f"  R[{a.reg}]  <- {value} ({'REAL via 0x6C' if a.real else 'INT via 0x6B'})",
        f"  PR[{a.pr}] <- joint {fmt_j(joints)}",
        f"           current PR[{a.pr}]: {fmt_j(old_pr.j)}",
        f"           ({rb.frames(old_pr.header)} and axes 7-9 are kept)",
        "",
        "Check on the pendant first that these indices are unused.",
    ]
    if a.pr == 5:
        lines.append("!! PR[5] is the ROS2.TP target. Do not run ROS2.TP after this test.")
    if not confirm("WRITE TEST (static, no motion)", lines):
        print("Aborted, nothing written.")
        return 1

    if a.real:
        rb.write_real(a.reg, value)
    else:
        rb.write_int(a.reg, int(value))
    rb.write_pr_joint(a.pr, new_pr)

    print("\nRead back:")
    print(f"  R[{a.reg}] as int : {rb.read_int(a.reg)}")
    print(f"  R[{a.reg}] as real: {rb.read_real(a.reg):.4f}")
    back = rb.read_pr_joint(a.pr)
    print(f"  PR[{a.pr}] joint  : {fmt_j(back.j)}")
    try:
        print(f"  PR[{a.pr}] cart   : {rb.describe_cart(rb.read_pr_cart(a.pr))}")
    except CipError as e:
        print(f"  PR[{a.pr}] cart   : not available ({e})")
    ok = all(abs(x - y) < 1e-3 for x, y in zip(back.j, joints))
    print("  joint read-back " + ("matches" if ok else "DOES NOT MATCH"))

    print("\nCheck on the teach pendant:")
    print(f"  DATA > Registers     : R[{a.reg}] = {value}")
    print(f"  DATA > Position Reg  : PR[{a.pr}], press POSITION, then [REPRE] > Joint:")
    print(f"                         J1..J6 = 10, 20, 30, 40, 50, 60")
    print("  Do NOT move the robot to this PR: the values are made up.")
    return 0 if ok else 1


def estimate_lag(samples: list[tuple[float, float, float]], max_lag: float = 1.5) -> float | None:
    """samples = [(t, commanded, actual)] for the moving joint.
    Returns the delay L that best fits actual(t) = commanded(t - L)."""
    if len(samples) < 10:
        return None
    ts = [s[0] for s in samples]
    cmd = [s[1] for s in samples]

    def cmd_at(t: float) -> float | None:
        if t < ts[0] or t > ts[-1]:
            return None
        lo, hi = 0, len(ts) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if ts[mid] <= t:
                lo = mid
            else:
                hi = mid
        if ts[hi] == ts[lo]:
            return cmd[lo]
        f = (t - ts[lo]) / (ts[hi] - ts[lo])
        return cmd[lo] + f * (cmd[hi] - cmd[lo])

    best = None
    lag = 0.0
    while lag <= max_lag + 1e-9:
        err, n = 0.0, 0
        for t, _c, act in samples:
            c = cmd_at(t - lag)
            if c is not None:
                err += (act - c) ** 2
                n += 1
        if n > len(samples) // 2:
            mse = err / n
            if best is None or mse < best[1]:
                best = (lag, mse)
        lag += 0.01
    return None if best is None else best[0]


def mode_chase(rb: Fanuc, a) -> int:
    check_index("--target-pr", a.target_pr)
    check_index("--flag-reg", a.flag_reg)
    if not 1 <= a.joint <= 6:
        raise Refused("--joint must be 1..6")
    if a.amplitude <= 0 or a.period <= 0 or a.cycles < 1 or not 1 <= a.rate <= 100:
        raise Refused("need --amplitude > 0, --period > 0, --cycles >= 1, 1 <= --rate <= 100")
    if a.amplitude > a.max_offset_deg:
        raise Refused(f"--amplitude {a.amplitude} deg exceeds --max-offset-deg {a.max_offset_deg}")
    dt = 1.0 / a.rate
    peak_step = 2 * math.pi * a.amplitude / a.period * dt
    if peak_step > a.max_step_deg:
        raise Refused(
            f"peak step {peak_step:.3f} deg/update exceeds --max-step-deg {a.max_step_deg}; "
            "lower --amplitude, raise --period or raise --rate"
        )

    idx = a.joint - 1
    start = rb.cur_joint()
    target_now = rb.read_pr_joint(a.target_pr)
    flag_now = rb.read_int(a.flag_reg)
    duration = a.lead_in + a.cycles * a.period
    base = target_now.with_joints(start.j)

    lines = [
        f"Controller {rb.identity.name} at {rb.ip}, motion group {rb.group}.",
        "",
        f"Start (CURJPOS): {fmt_j(start.j)}",
        "",
        "Sequence (same registers the ROS 2 driver uses):",
        f"  1. PR[{a.target_pr}] <- start joints (current pose)",
        f"  2. R[{a.flag_reg}]  <- 1  (ROS2.TP moves to PR[{a.target_pr}] while R[{a.flag_reg}]=1)",
        "  3. wait for Enter (operator starts ROS2.TP in T1: deadman + SHIFT+FWD)",
        f"  4. stream PR[{a.target_pr}] at {a.rate:g} Hz for {duration:.1f} s:",
        f"       {a.lead_in:g} s holding start, then J{a.joint} = start {a.amplitude:+g}*sin(2*pi*t/{a.period:g} s),"
        f" {a.cycles} cycle(s)",
        f"       J{a.joint} range {start.j[idx] - a.amplitude:.3f} .. {start.j[idx] + a.amplitude:.3f} deg,"
        f" other joints fixed",
        f"       peak step {peak_step:.3f} deg/update (limit {a.max_step_deg}),"
        f" offset {a.amplitude} deg (limit {a.max_offset_deg})",
        "  5. return to start, wait for the robot to settle",
        f"  6. R[{a.flag_reg}]  <- 0",
        "",
        "Ctrl+C at any time: streaming stops and the flag is cleared.",
        "T1 ONLY. Keep the area around the robot clear.",
    ]
    if flag_now != 0:
        lines.append(f"!! R[{a.flag_reg}] is already {flag_now}. Is the ROS 2 driver or another client running?")
    if not confirm("CHASE TEST (robot WILL move)", lines):
        print("Aborted, nothing written.")
        return 1

    samples: list[tuple[float, float, float]] = []
    writes = 0
    overruns = 0
    clamps = 0
    max_other_dev = 0.0
    aborted = None
    flag_set = False
    t_stream = None
    t_last_write = None

    with StopRequest() as sr:
        try:
            rb.write_pr_joint(a.target_pr, base)
            rb.write_int(a.flag_reg, 1)
            flag_set = True
            print(f"\nPR[{a.target_pr}] = start pose, R[{a.flag_reg}] = 1.")
            print("Start ROS2.TP on the pendant (T1, deadman + SHIFT+FWD), then press Enter here.")
            print("(Ctrl+C then Enter aborts.)")
            try:
                input()
            except EOFError:
                sr.stop = True
            if sr.stop:
                raise Refused("aborted before streaming")

            last = start.j[idx]
            t0 = time.monotonic()
            t_stream = t0
            next_t = t0
            phase = "wave"
            settle_start = None
            while not sr.stop:
                now = time.monotonic()
                t = now - t0
                tt = t - a.lead_in
                if phase == "wave":
                    if tt >= a.cycles * a.period:
                        phase = "return"
                        desired = start.j[idx]
                    else:
                        desired = start.j[idx] + (a.amplitude * math.sin(2 * math.pi * tt / a.period) if tt > 0 else 0.0)
                else:
                    desired = start.j[idx]

                if phase in ("wave", "return"):
                    step = max(-a.max_step_deg, min(a.max_step_deg, desired - last))
                    if abs(step - (desired - last)) > 1e-9:
                        clamps += 1
                    cmd = last + step
                    if abs(cmd - start.j[idx]) > a.max_offset_deg + 1e-9:
                        raise Refused("internal: commanded offset beyond limit")
                    j = list(start.j)
                    j[idx] = cmd
                    rb.write_pr_joint(a.target_pr, base.with_joints(j))
                    writes += 1
                    t_last_write = time.monotonic()
                    last = cmd
                    if phase == "return" and abs(cmd - start.j[idx]) < 1e-9:
                        phase = "settle"
                        settle_start = time.monotonic()

                act = rb.cur_joint()
                samples.append((time.monotonic() - t0, last, act.j[idx]))
                for k in range(6):
                    if k != idx:
                        max_other_dev = max(max_other_dev, abs(act.j[k] - start.j[k]))
                if max_other_dev > a.other_joint_tol:
                    raise Refused(
                        f"a joint other than J{a.joint} moved {max_other_dev:.3f} deg "
                        f"(> --other-joint-tol {a.other_joint_tol}); wrong PR or another program running?"
                    )
                if phase == "settle":
                    if abs(act.j[idx] - start.j[idx]) < a.settle_tol:
                        break
                    if time.monotonic() - settle_start > a.settle_timeout:
                        print(f"robot did not settle within {a.settle_timeout} s (keys released?)")
                        break

                next_t += dt
                delay = next_t - time.monotonic()
                if delay < 0:
                    overruns += 1
                    next_t = time.monotonic()
                else:
                    sr.sleep(delay)
            if sr.stop:
                aborted = "Ctrl+C"
        except Refused as e:
            aborted = str(e)
        except (CipError, OSError) as e:
            aborted = f"communication error: {e}"
        except KeyboardInterrupt:
            aborted = "forced Ctrl+C"
        finally:
            if flag_set:
                safe_write_int(rb, a.flag_reg, 0)

    if aborted:
        print(f"\nSTOPPED: {aborted}")
        print(f"PR[{a.target_pr}] holds the last complete target that was written; R[{a.flag_reg}] cleared.")

    if samples and t_stream is not None:
        elapsed = max((t_last_write or time.monotonic()) - t_stream, 1e-6)
        acts = [s[2] for s in samples]
        moved = max(acts) - min(acts)
        print("\nSummary")
        print(f"  PR writes          : {writes} in {elapsed:.2f} s = {writes / elapsed:.1f} Hz (target {a.rate:g} Hz)")
        print(f"  loop overruns      : {overruns}   rate-limit clamps: {clamps}")
        print(f"  J{a.joint} actual travel   : {moved:.3f} deg (commanded {2 * a.amplitude:.3f} deg peak-to-peak)")
        print(f"  other joints max dev: {max_other_dev:.4f} deg")
        if moved > 0.2 * a.amplitude:
            lag = estimate_lag(samples)
            if lag is not None:
                print(f"  command->motion lag: ~{lag * 1000:.0f} ms (best fit of actual vs commanded)")
        else:
            print("  robot barely moved: no lag estimate (was ROS2.TP running with keys held?)")
    print(f"\nCSV log: {rb.log.path}")
    return 1 if aborted else 0


def wait_for_ack(rb: Fanuc, a, sr: StopRequest, seq: int, joint_mode: bool) -> tuple[bool, float, float | None]:
    """Poll the ack register; returns (acked, seconds, first_motion_seconds)."""
    t0 = time.monotonic()
    ref = rb.cur_joint().j if joint_mode else rb.cur_cart().xyzwpr[:3]
    first_motion = None
    while not sr.stop:
        el = time.monotonic() - t0
        pos = rb.cur_joint().j if joint_mode else rb.cur_cart().xyzwpr[:3]
        if first_motion is None:
            dev = max(abs(p - r) for p, r in zip(pos, ref))
            if dev > (0.02 if joint_mode else 0.1):
                first_motion = el
        if rb.read_int(a.ack_reg) == seq:
            return True, time.monotonic() - t0, first_motion
        if el > a.timeout:
            return False, el, first_motion
        sr.sleep(0.05)
    return False, time.monotonic() - t0, first_motion


def mode_step(rb: Fanuc, a) -> int:
    for name in ("seq_reg", "ack_reg", "target_pr"):
        check_index("--" + name.replace("_", "-"), getattr(a, name))
    if a.seq_reg == a.ack_reg:
        raise Refused("--seq-reg and --ack-reg must differ")
    joint_mode = a.joint is not None

    seq = rb.read_int(a.seq_reg)
    ack = rb.read_int(a.ack_reg)
    if seq != ack:
        raise Refused(
            f"R[{a.seq_reg}]={seq} != R[{a.ack_reg}]={ack}: STEP_TEST has a pending target or the registers "
            f"are not initialised. Set R[{a.seq_reg}]=R[{a.ack_reg}] on the pendant first."
        )

    if joint_mode:
        if not 1 <= a.joint <= 6:
            raise Refused("--joint must be 1..6")
        if abs(a.joint_deg) > a.max_offset_deg:
            raise Refused(f"--joint-deg {a.joint_deg} exceeds --max-offset-deg {a.max_offset_deg}")
        start_j = rb.cur_joint()
        base = rb.read_pr_joint(a.target_pr)
        j = list(start_j.j)
        j[a.joint - 1] += a.joint_deg
        targets = [base.with_joints(j), base.with_joints(start_j.j)]
        desc = [fmt_j(t.j) for t in targets]
        start_desc = fmt_j(start_j.j)
        frames = rb.frames(base.header)
    else:
        if abs(a.distance) > a.max_offset_mm:
            raise Refused(f"--distance {a.distance} mm exceeds --max-offset-mm {a.max_offset_mm}")
        cur_c = rb.cur_cart()
        cur_frames = rb.frames(cur_c.header)
        start_c = rb.writable_cart(cur_c)
        k = "xyz".index(a.axis)
        c = list(start_c.xyzwpr)
        c[k] += a.distance
        targets = [start_c.with_xyzwpr(c), start_c.with_xyzwpr(start_c.xyzwpr)]
        desc = [fmt_c(t.xyzwpr) for t in targets]
        start_desc = rb.describe_cart(start_c)
        frames = rb.frames(start_c.header)
        if start_c.header != cur_c.header:
            frames += f"; CURPOS was read in {cur_frames}"

    move = f"J{a.joint} {a.joint_deg:+g} deg" if joint_mode else f"{a.axis.upper()} {a.distance:+g} mm"
    lines = [
        f"Controller {rb.identity.name} at {rb.ip}, motion group {rb.group}.",
        "",
        f"Start: {start_desc}",
        f"Move : {move}, then back to start. One move per confirmation of the ack register.",
        "",
        f"  target 1: PR[{a.target_pr}] <- {desc[0]}",
        f"  target 2: PR[{a.target_pr}] <- {desc[1]}",
        f"  for each: write PR[{a.target_pr}], read it back, then R[{a.seq_reg}] <- R[{a.ack_reg}]+1,",
        f"            wait up to {a.timeout:g} s for STEP_TEST to set R[{a.ack_reg}]",
        "",
        f"PR frame data: {frames}.",
        "STEP_TEST's UFRAME_NUM/UTOOL_NUM must be the frames CURPOS was read in (the active ones).",
        "Operator: run STEP_TEST in T1 holding deadman + SHIFT+FWD.",
        "If the ack does not arrive (keys released), the pending step is cancelled and the test stops.",
    ]
    if not confirm("STEP TEST (robot WILL move)", lines):
        print("Aborted, nothing written.")
        return 1

    result = 0
    with StopRequest() as sr:
        for n, target in enumerate(targets, 1):
            if sr.stop:
                result = 1
                break
            try:
                if joint_mode:
                    rb.write_pr_joint(a.target_pr, target)
                    back = rb.read_pr_joint(a.target_pr)
                    same = all(abs(x - y) < 1e-3 for x, y in zip(back.j, target.j))
                else:
                    rb.write_pr_cart(a.target_pr, target)
                    back = rb.read_pr_cart(a.target_pr)
                    same = all(abs(x - y) < 1e-3 for x, y in zip(back.xyzwpr, target.xyzwpr))
                if not same:
                    print(f"PR[{a.target_pr}] read-back differs from what was written; stopping.")
                    result = 1
                    break
                seq = ack + 1
                rb.write_int(a.seq_reg, seq)
                print(f"target {n}: R[{a.seq_reg}] = {seq}, waiting for R[{a.ack_reg}] ...", flush=True)
                acked, secs, first = wait_for_ack(rb, a, sr, seq, joint_mode)
            except (CipError, OSError) as e:
                print(f"communication error: {e}")
                safe_write_int(rb, a.seq_reg, ack)
                result = 1
                break
            if acked:
                fm = f", motion started after {first * 1000:.0f} ms" if first is not None else ""
                print(f"target {n}: acknowledged after {secs:.2f} s{fm}")
                ack = seq
            else:
                why = "Ctrl+C" if sr.stop else f"no ack within {a.timeout:g} s (operator released the keys?)"
                print(f"target {n}: STALLED: {why}")
                print(f"cancelling: R[{a.seq_reg}] <- {ack} (if the move already began, it completes on resume).")
                safe_write_int(rb, a.seq_reg, ack)
                result = 1
                break
    print(f"\nCSV log: {rb.log.path}")
    return result


DIRECTIONS = {"+x": (0, 1), "-x": (0, -1), "+y": (1, 1), "-y": (1, -1), "+z": (2, 1), "-z": (2, -1)}


def mode_seam(rb: Fanuc, a) -> int:
    for name in ("start_pr", "first_pr", "start_reg", "count_reg"):
        check_index("--" + name.replace("_", "-"), getattr(a, name))
    if a.points < 2 or a.spacing <= 0:
        raise Refused("need --points >= 2 and --spacing > 0")
    length = (a.points - 1) * a.spacing
    if length > a.max_seam_mm:
        raise Refused(f"seam length {length:g} mm exceeds --max-seam-mm {a.max_seam_mm}")
    last_pr = a.first_pr + a.points - 1
    prs = range(a.first_pr, last_pr + 1)
    if a.start_pr in prs:
        raise Refused(f"PR[{a.first_pr}..{last_pr}] would overwrite the start pose PR[{a.start_pr}]")
    if a.start_reg == a.count_reg:
        raise Refused("--start-reg and --count-reg must differ")

    r_start = rb.read_int(a.start_reg)
    if r_start != 0:
        raise Refused(f"R[{a.start_reg}]={r_start}: SEAM_TEST may be running. Set it to 0 on the pendant first.")
    start = rb.read_pr_cart(a.start_pr)
    base = rb.writable_cart(start)
    k, sign = DIRECTIONS[a.direction]
    points = []
    for i in range(a.points):
        c = list(start.xyzwpr)
        c[k] += sign * i * a.spacing
        points.append(base.with_xyzwpr(c))

    lines = [
        f"Controller {rb.identity.name} at {rb.ip}, motion group {rb.group}.",
        "",
        f"Start pose PR[{a.start_pr}] (operator stored LPOS at the seam start):",
        f"      {rb.describe_cart(start)}",
        "",
        f"{a.points} points, {a.spacing:g} mm apart along user-frame {a.direction.upper()},"
        f" total {length:g} mm (limit {a.max_seam_mm:g}):",
    ]
    for pr, p in zip(prs, points):
        lines.append(f"  PR[{pr}] <- {fmt_c(p.xyzwpr)}")
    lines += [
        f"  Turns and config copied from PR[{a.start_pr}] ({rb.frames(start.header)}).",
        f"  then R[{a.count_reg}] <- {last_pr}, then R[{a.start_reg}] <- 1",
        "",
        "!! SEAM_TEST contains Arc Start. Disable welding on the pendant (WELD ENBL off) and",
        "   check that the welder is not armed BEFORE running it.",
        "SEAM_TEST's UFRAME_NUM/UTOOL_NUM must match the frames of PR[{}] above.".format(a.start_pr),
    ]
    if base.header != start.header:
        lines.append(
            f"!! written with UF/UT not set (R-30iB): SEAM_TEST's frames decide how X..R are read,"
            f" so they must be exactly those of PR[{a.start_pr}]."
        )
    if a.first_pr != 10:
        lines.append(f"!! SEAM_TEST as printed starts at PR[10] (R[62]=11). Edit it for --first-pr {a.first_pr}.")
    if 5 in prs:
        lines.append("!! this range includes PR[5], the ROS2.TP target.")
    if not confirm("SEAM DRY RUN (robot WILL move when SEAM_TEST runs)", lines):
        print("Aborted, nothing written.")
        return 1

    for pr, p in zip(prs, points):
        rb.write_pr_cart(pr, p)
        back = rb.read_pr_cart(pr)
        if any(abs(x - y) > 1e-3 for x, y in zip(back.xyzwpr, p.xyzwpr)):
            print(f"PR[{pr}] read-back differs from what was written; not starting.")
            return 1
    rb.write_int(a.count_reg, last_pr)
    rb.write_int(a.start_reg, 1)
    print(f"\nPR[{a.first_pr}..{last_pr}] written, R[{a.count_reg}]={last_pr}, R[{a.start_reg}]=1.")
    print("Operator: run SEAM_TEST in T1 (welding disabled), deadman + SHIFT+FWD.")

    if not a.watch:
        return 0
    print(f"Logging CURPOS until SEAM_TEST clears R[{a.start_reg}] (Ctrl+C to stop watching)...")
    with StopRequest() as sr:
        try:
            while not sr.stop:
                rb.cur_cart()
                if rb.read_int(a.start_reg) == 0:
                    print("SEAM_TEST finished (R[%d]=0)." % a.start_reg)
                    break
                sr.sleep(0.1)
        except (CipError, OSError) as e:
            print(f"communication error: {e}")
        if sr.stop:
            print(f"Stopped watching. Clearing R[{a.start_reg}] so SEAM_TEST cannot start later;")
            print("this does NOT stop a SEAM_TEST that is already moving: release the keys for that.")
            safe_write_int(rb, a.start_reg, 0)
    print(f"\nCSV log: {rb.log.path}")
    return 0


def mode_dump(rb: Fanuc, a) -> int:
    j1 = rb.cur_joint()
    c = rb.cur_cart()
    j2 = rb.cur_joint()
    drift = max(abs(x - y) for x, y in zip(j1.j, j2.j))
    if drift > 0.01:
        print(f"!! robot moved {drift:.3f} deg during the dump; the joint and Cartesian values may not match")

    def jdict(p: JointPos):
        uf, ut = decode_header(p.header, rb.layout)
        j = p.j
        return {
            "joints_deg": j,
            # The ROS 2 driver (fanuc_eth_ip.cpp) converts FANUC J3 to URDF J3 as j3 + j2.
            "joints_urdf_convention_deg": [j[0], j[1], j[2] + j[1], j[3], j[4], j[5]],
            "uf": uf,
            "ut": ut,
            "header_hex": p.header.hex(),
        }

    def cdict(p: CartPos):
        uf, ut = decode_header(p.header, rb.layout)
        return {
            "xyz_mm": p.xyzwpr[:3],
            "wpr_deg": p.xyzwpr[3:],
            "turns": list(p.turns),
            "config_byte_hex": f"{p.cfg[3]:02x}",
            "ext": p.ext,
            "uf": uf,
            "ut": ut,
            "header_hex": p.header.hex(),
        }

    out = {
        "time": datetime.now().isoformat(timespec="seconds"),
        "ip": rb.ip,
        "identity": vars(rb.identity),
        "pr_header_layout": rb.layout,
        "group": rb.group,
        "units": "degrees and millimetres (FANUC native)",
        "curjpos": jdict(j1),
        "curpos": cdict(c),
        "joint_drift_during_dump_deg": drift,
    }
    if a.pr:
        out["pr"] = {"index": a.pr, "joint": jdict(rb.read_pr_joint(a.pr)), "cart": cdict(rb.read_pr_cart(a.pr))}

    path = Path(a.out) if a.out else rb.log.path.with_suffix(".json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, indent=2))
    print(f"CURJPOS: {fmt_j(j1.j)}")
    print(f"CURPOS : {rb.describe_cart(c)}")
    print(f"\nSaved {path}")
    return 0


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--ip", required=True, help="controller IP address (no default)")
    common.add_argument("--group", type=int, default=1, help="motion group (default 1)")
    common.add_argument(
        "--controller",
        choices=["auto", "r30ib", "plus"],
        default="auto",
        help="PR header layout; auto = from the Identity product code (default auto)",
    )
    common.add_argument("--log-dir", default=str(Path(__file__).resolve().parent / "logs"), help="CSV log folder")
    common.add_argument("--max-step-deg", type=float, default=0.5, help="max joint change per streamed update")
    common.add_argument("--max-offset-deg", type=float, default=5.0, help="max total joint offset from start")
    common.add_argument("--max-offset-mm", type=float, default=20.0, help="max Cartesian offset for step")
    common.add_argument("-v", "--verbose", action="store_true", help="show pycomm3 debug output")

    p = argparse.ArgumentParser(
        description="FANUC EtherNet/IP connection and motion test (joints in deg, positions in mm).",
    )
    sub = p.add_subparsers(dest="mode", required=True)

    s = sub.add_parser("check", parents=[common], help="connect, identity, read R and PR (no writes)")
    s.add_argument("--reg", type=int, default=1, help="numeric register to read (default 1)")
    s.add_argument("--pr", type=int, default=1, help="position register to read (default 1)")

    s = sub.add_parser("write", parents=[common], help="write R and a fake joint PR, read back (no motion)")
    s.add_argument("--reg", type=int, default=50, help="numeric register to write (default 50)")
    s.add_argument("--pr", type=int, default=50, help="position register to write (default 50)")
    s.add_argument("--real", action="store_true", help="write 42.5 via 0x6C instead of 4242 via 0x6B")

    s = sub.add_parser("chase", parents=[common], help="stream a joint sine into the ROS2.TP target PR")
    s.add_argument("--target-pr", type=int, default=5, help="PR that ROS2.TP moves to (default 5, = the driver's target_pr on the CRX)")
    s.add_argument("--flag-reg", type=int, default=1, help="ROS2.TP run flag register (default 1)")
    s.add_argument("--joint", type=int, default=6, help="joint to move, 1..6 (default 6)")
    s.add_argument("--amplitude", type=float, default=3.0, help="sine amplitude in deg (default 3)")
    s.add_argument("--period", type=float, default=4.0, help="sine period in s (default 4)")
    s.add_argument("--cycles", type=int, default=2, help="number of periods (default 2)")
    s.add_argument("--rate", type=float, default=25.0, help="update rate in Hz (default 25)")
    s.add_argument("--lead-in", type=float, default=1.0, help="seconds holding the start pose first (default 1)")
    s.add_argument("--settle-tol", type=float, default=0.05, help="deg, end-of-test settle tolerance")
    s.add_argument("--settle-timeout", type=float, default=5.0, help="s to wait for the robot to settle")
    s.add_argument("--other-joint-tol", type=float, default=1.0, help="abort if another joint moves more (deg)")

    s = sub.add_parser("step", parents=[common], help="step-and-confirm moves with STEP_TEST")
    s.add_argument("--seq-reg", type=int, default=70, help="sequence register written by the PC (default 70)")
    s.add_argument("--ack-reg", type=int, default=71, help="ack register written by STEP_TEST (default 71)")
    s.add_argument("--target-pr", type=int, default=3, help="PR that STEP_TEST moves to (default 3)")
    s.add_argument("--axis", choices=["x", "y", "z"], default="z", help="Cartesian axis (default z)")
    s.add_argument("--distance", type=float, default=10.0, help="Cartesian step in mm (default 10)")
    s.add_argument("--joint", type=int, help="move this joint instead of a Cartesian step")
    s.add_argument("--joint-deg", type=float, default=2.0, help="joint step in deg (default 2)")
    s.add_argument("--timeout", type=float, default=30.0, help="s to wait for each ack (default 30)")

    s = sub.add_parser("seam", parents=[common], help="write a straight dry-run seam for SEAM_TEST")
    s.add_argument("--start-pr", type=int, default=1, help="PR holding the seam start LPOS (default 1)")
    s.add_argument("--first-pr", type=int, default=10, help="first seam point PR (default 10)")
    s.add_argument("--points", type=int, default=10, help="number of points (default 10)")
    s.add_argument("--spacing", type=float, default=5.0, help="mm between points (default 5)")
    s.add_argument("--direction", choices=sorted(DIRECTIONS), default="+x", help="user-frame direction")
    s.add_argument("--start-reg", type=int, default=60, help="SEAM_TEST start flag (default 60)")
    s.add_argument("--count-reg", type=int, default=61, help="register for the last PR index (default 61)")
    s.add_argument("--max-seam-mm", type=float, default=50.0, help="max total seam length (default 50)")
    s.add_argument("--no-watch", dest="watch", action="store_false", help="exit right after writing")

    s = sub.add_parser("dump", parents=[common], help="save joint + Cartesian of the same pose to JSON")
    s.add_argument("--pr", type=int, help="also dump this PR in both representations")
    s.add_argument("--out", help="JSON path (default next to the CSV log)")
    return p


def main(argv=None) -> int:
    a = build_parser().parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.CRITICAL)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log = CsvLog(Path(a.log_dir) / f"{a.mode}_{stamp}.csv")
    rb = Fanuc(a.ip, a.group, a.controller, log)
    try:
        rb.connect()
        if rb.layout == "unknown":
            print(
                f"!! unknown product code {rb.identity.product_code}: UF/UT cannot be decoded. "
                "Pass --controller r30ib or --controller plus. Raw headers are still copied unchanged."
            )
        modes = {
            "check": mode_check,
            "write": mode_write,
            "chase": mode_chase,
            "step": mode_step,
            "seam": mode_seam,
            "dump": mode_dump,
        }
        return modes[a.mode](rb, a)
    except Refused as e:
        print(f"REFUSED: {e}")
        return 2
    except ConnectionError as e:
        print(f"CONNECTION FAILED: {e}")
        return 3
    except CipError as e:
        print(f"CIP ERROR: {e}")
        return 4
    except KeyboardInterrupt:
        print("\ninterrupted")
        return 130
    finally:
        rb.close()
        log.close()


if __name__ == "__main__":
    sys.exit(main())
