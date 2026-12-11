"""A-012: fanuc/FanucHw (HEAD) ignores the flag_register/target_pr hardware params the ARC Mate
xacro passes, and on_init unconditionally writes PR[cmd_pos_register] = current pose and R[1] = 1,
even with read_only=true ("never writes to the controller"). On the lab R-30iB R[1] is the
occupied 'BRZINA J' register, and CHASE_TEST waits on R[72], which the driver never sets.
Expected after the fix: read_only=true -> zero SET requests to the controller; read_only=false ->
R[flag_register] (72) = 1 and PR[target_pr] written, R[1] never touched, R[72] = 0 after shutdown.

Runs the installed fanuc/FanucHw plugin inside a real ros2_control_node (ROS_DOMAIN_ID=97),
with the robot_description produced by the production ARC Mate real xacro, against the repo's
fake EtherNet/IP controller (tools/fake_fanuc_controller.py) on 127.0.0.1:44818 (port fixed in
fanuc_eth_ip). Every Set_Attribute_Single the plugin sends is recorded.

Run (ROS sourced, nothing else on domain 97 or port 44818):
  taskset -c 0,1 nice -n 19 prlimit --as=4000000000 -- python3 -m pytest -q \
      tools/test_audit_A012_fanuc_hw_registers.py
"""
import importlib.util
import json
import os
import shutil
import signal
import socket
import socketserver
import struct
import subprocess
import threading
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2]  # .../src
ARCMATE_BRINGUP = SRC / "robots" / "fanuc_arcmate100ic" / "arcmate100ic_weld_bringup"
XACRO = ARCMATE_BRINGUP / "urdf" / "arcmate100ic_weld_real.urdf.xacro"
CONTROLLERS = ARCMATE_BRINGUP / "config" / "arcmate100ic_real_controllers.yaml"
DOMAIN = "97"
SETTLE_S = 6.0  # several 25 Hz write() cycles after hardware activation

pytestmark = pytest.mark.skipif(
    shutil.which("ros2") is None or shutil.which("xacro") is None,
    reason="ROS 2 environment not sourced",
)


def _load_fake():
    spec = importlib.util.spec_from_file_location("fake_fanuc_controller", HERE / "fake_fanuc_controller.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class RecordingFake:
    """Fake R-30iB that records every SET (register class, instance, attribute, value)."""

    def __init__(self, joints_deg=(10.0, 20.0, -5.0, 0.0, 30.0, 0.0)):
        fake = _load_fake()
        self.ctrl = fake.Controller(list(joints_deg), 60.0, 5.0, target_pr=2)
        self.sets = []  # (cls, attr, value)
        self.gets = 0
        orig = fake.handle_cip

        def recording_handle_cip(ctrl, request):
            service, words = request[0], request[1]
            path, data = request[2:2 + 2 * words], request[2 + 2 * words:]
            try:
                p = fake.parse_path(path)
            except ValueError:
                p = {}
            if service == fake.SET_ATTRIBUTE_SINGLE:
                cls, attr = p.get("class"), p.get("attribute")
                if cls == 0x6B and len(data) >= 4:
                    value = struct.unpack_from("<i", data)[0]
                elif cls == 0x7C and len(data) >= 40:
                    value = tuple(round(v, 3) for v in struct.unpack_from("<10f", data)[1:7])
                else:
                    value = bytes(data)
                self.sets.append((cls, attr, value))
            else:
                self.gets += 1
            return orig(ctrl, request)

        fake.handle_cip = recording_handle_cip  # make_handler resolves handle_cip at call time
        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.server = socketserver.ThreadingTCPServer(("127.0.0.1", 44818), fake.make_handler(self.ctrl))
        self.server.daemon_threads = True
        self.server.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    def register_sets(self):
        return [(a, v) for c, a, v in self.sets if c == 0x6B]

    def pr_sets(self):
        return [(a, v) for c, a, v in self.sets if c == 0x7C]


def _domain_empty():
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    out = subprocess.run(["ros2", "node", "list"], env=env, capture_output=True, text=True, timeout=60)
    return out.stdout.strip() == ""


def _run_stack(tmp_path, read_only, fake, log_name):
    urdf = subprocess.run(
        ["xacro", str(XACRO), "hardware_plugin:=fanuc/FanucHw", "robot_ip:=127.0.0.1",
         f"read_only:={read_only}", "flag_register:=72", "target_pr:=2", "wrist_camera:=none",
         "camera_calibration:=", "cell:=none", "torch:=none",
         "tcp_xyz:=-0.0825 -0.0014 0.3892", "tcp_rpy:=0 -0.6026 0.0174"],
        capture_output=True, text=True, check=True, timeout=120).stdout
    assert "<param name=\"flag_register\">72</param>" in urdf
    assert "<param name=\"target_pr\">2</param>" in urdf
    rsp_params = tmp_path / "rsp_params.yaml"
    rsp_params.write_text("robot_state_publisher:\n  ros__parameters:\n    robot_description: "
                          + json.dumps(urdf) + "\n")

    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, RCUTILS_COLORIZED_OUTPUT="0")
    logs = Path("/root/arms_ws_audit/logs")
    logs.mkdir(exist_ok=True)
    log = open(logs / f"{log_name}_{time.strftime('%Y%m%dT%H%M%S')}.log", "w")
    rsp = subprocess.Popen(
        ["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
         "--params-file", str(rsp_params)],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    cm = subprocess.Popen(
        ["ros2", "run", "controller_manager", "ros2_control_node", "--ros-args",
         "--params-file", str(CONTROLLERS), "-r", "~/robot_description:=/robot_description"],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 60
        while fake.gets == 0 and time.monotonic() < deadline:  # plugin on_init reached the controller
            assert cm.poll() is None, "ros2_control_node exited early"
            assert rsp.poll() is None, "robot_state_publisher exited early"
            time.sleep(0.2)
        assert fake.gets > 0, "FanucHw never connected to the fake controller"
        time.sleep(SETTLE_S)
    finally:
        for proc in (cm, rsp):  # only our own processes, by PID/process group
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in (cm, rsp):
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=5)
        log.close()


@pytest.fixture
def fake():
    if not _domain_empty():
        pytest.skip(f"ROS_DOMAIN_ID={DOMAIN} is not empty")
    f = RecordingFake()
    yield f
    f.close()


def test_read_only_never_writes_to_controller(tmp_path, fake):
    _run_stack(tmp_path, "true", fake, "verify_A-012_read_only_stack")
    print("register SETs:", fake.register_sets()[:5], "PR SETs:", fake.pr_sets()[:3])
    assert fake.register_sets() == [], (
        f"read_only=true wrote registers {sorted(set(a for a, _ in fake.register_sets()))}: "
        f"{fake.register_sets()[:5]}")
    assert fake.pr_sets() == [], (
        f"read_only=true wrote position registers {sorted(set(a for a, _ in fake.pr_sets()))}: "
        f"{fake.pr_sets()[:3]}")


def test_read_write_uses_flag_register_not_r1(tmp_path, fake):
    _run_stack(tmp_path, "false", fake, "verify_A-012_read_write_stack")
    regs = fake.register_sets()
    print("register SETs:", regs[:5], "PR attrs:", sorted(set(a for a, _ in fake.pr_sets())))
    assert (72, 1) in regs, f"run flag R[72] (flag_register) never set to 1; register SETs: {regs[:5]}"
    assert all(a != 1 for a, _ in regs), f"R[1] ('BRZINA J' on the lab controller) was written: {regs[:5]}"
    assert any(a == 2 for a, _ in fake.pr_sets()), "PR[target_pr=2] never written"
    # ros2_control_node SIGINT deactivates the hardware: the run flag must be cleared again.
    assert fake.ctrl.registers.get(72) == 0, "R[72] left set after shutdown (no on_deactivate reset)"
