"""A-013: fanuc/FanucHw keeps writing the last JTC command (stale target A) into the command PR
every cycle while R[1]=1, even after the arm has been moved elsewhere (TP stopped + jog, or
HOLD/E-stop before the trajectory ended). Nothing in the driver or the JTC (open_loop_control,
no tolerances) compares command with measured position, so when ROS2.TP is restarted the arm
drives from B back to the stale A on its own, with no ROS goal.
Expected after the fix: when |command - measured| exceeds a threshold with no active trajectory,
write() puts the measured position into the PR (and/or reports ERROR), so restarting ROS2.TP
does not move the arm.

Runs the installed fanuc/FanucHw plugin in a real ros2_control_node with the production CRX
xacro (crx10ia_l.xacro) and fanuc_control/config/controllers.yaml (JTC manipulator_controller),
on ROS_DOMAIN_ID=97, against the repo's fake EtherNet/IP controller (tools/fake_fanuc_controller.py)
on 127.0.0.2:44818 (port fixed in fanuc_eth_ip; 127.0.0.2 so it does not clash with another
fake on 127.0.0.1). The fake stands in for ROS2.TP: while R[1]==1 and "TP running" it tracks PR[5].

Run (ROS sourced, domain 97 empty):
  taskset -c 0,1 nice -n 19 prlimit --as=4000000000 -- python3 -m pytest -q -s \
      tools/test_audit_A013_fanuc_stale_pr_after_jog.py
"""
import importlib.util
import math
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
REPO = HERE.parent
XACRO = REPO / "crx_description" / "urdf" / "crx10ia_l" / "crx10ia_l.xacro"
TCP_YAML = REPO / "crx_description" / "config" / "calibration" / "welding_tcp_default.yaml"
CONTROLLERS = REPO / "fanuc_control" / "config" / "controllers.yaml"
DOMAIN = 97
FAKE_IP = "127.0.0.2"
CMD_PR = 5
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
LOGS = Path("/root/arms_ws_audit/logs")

pytestmark = pytest.mark.skipif(
    shutil.which("ros2") is None or shutil.which("xacro") is None,
    reason="ROS 2 environment not sourced",
)


def _load_fake():
    spec = importlib.util.spec_from_file_location("fake_fanuc_controller_a013", HERE / "fake_fanuc_controller.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Fake:
    """Fake R-30iB; records every write to PR[CMD_PR]. tp_running=False models ROS2.TP aborted."""

    def __init__(self):
        fake = _load_fake()
        self.mod = fake
        self.ctrl = fake.Controller([0.0, 0.0, 0.0, 0.0, -90.0, 0.0], 60.0, 5.0, target_pr=CMD_PR)
        self.tp_running = True
        self.pr_log = []  # (t, [J1..J6] deg as written to PR)
        self.gets = 0
        orig_handle, orig_write_pr = fake.handle_cip, self.ctrl.write_pr

        def handle(ctrl, request):
            if request[0] == fake.GET_ATTRIBUTE_SINGLE:
                self.gets += 1
            return orig_handle(ctrl, request)

        def write_pr(values):
            self.pr_log.append((time.monotonic(), [round(v, 3) for v in values[1:7]]))
            orig_write_pr(values)

        fake.handle_cip = handle
        self.ctrl.write_pr = write_pr
        orig_loop_speed = self.ctrl.speed

        def motion_loop(period=0.004):  # ROS2.TP: J PR[5] while R[1]=1, only if the program runs
            while True:
                time.sleep(period)
                with self.ctrl.lock:
                    if not self.tp_running or self.ctrl.registers.get(1, 0) != 1:
                        continue
                    cap = orig_loop_speed * period
                    self.ctrl.joints = [j + max(-cap, min(cap, t - j))
                                        for j, t in zip(self.ctrl.joints, self.ctrl.target)]

        threading.Thread(target=motion_loop, daemon=True).start()
        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.server = socketserver.ThreadingTCPServer((FAKE_IP, 44818), fake.make_handler(self.ctrl))
        self.server.daemon_threads = True
        self.server.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def joints(self):
        with self.ctrl.lock:
            return list(self.ctrl.joints)

    def jog_to(self, joints_deg):
        with self.ctrl.lock:
            self.ctrl.joints = list(joints_deg)

    def close(self):
        self.server.shutdown()
        self.server.server_close()


def _env():
    return dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), RCUTILS_COLORIZED_OUTPUT="0")


def _domain_empty():
    out = subprocess.run(["ros2", "node", "list"], env=_env(), capture_output=True, text=True, timeout=60)
    return out.stdout.strip() == ""


def _stop(procs):
    for proc in procs:  # only our own processes, by process group
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
    for proc in procs:
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)


@pytest.fixture
def stack(tmp_path):
    if not _domain_empty():
        pytest.skip(f"ROS_DOMAIN_ID={DOMAIN} is not empty")
    fake = Fake()
    urdf = subprocess.run(
        ["xacro", str(XACRO), "robot_type:=crx10ia_l", "use_mock_hardware:=false",
         f"robot_ip:={FAKE_IP}", "read_only:=false", "use_rmi:=false", f"cmd_pos_register:={CMD_PR}",
         "gz:=false", "wrist_camera:=none", "camera_calibration:=", f"tcp_calibration:={TCP_YAML}",
         "cell:=false"],
        capture_output=True, text=True, check=True, timeout=120).stdout
    assert "<plugin>fanuc/FanucHw</plugin>" in urdf
    import yaml
    rsp_params = tmp_path / "rsp.yaml"
    rsp_params.write_text(yaml.safe_dump(
        {"robot_state_publisher": {"ros__parameters": {"robot_description": urdf}}}))
    LOGS.mkdir(exist_ok=True)
    log = open(LOGS / "verify_A-013_stack.log", "w")
    procs = []
    try:
        procs.append(subprocess.Popen(
            ["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
             "--params-file", str(rsp_params)],
            env=_env(), stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        procs.append(subprocess.Popen(
            ["ros2", "run", "controller_manager", "ros2_control_node", "--ros-args",
             "--params-file", str(CONTROLLERS), "-r", "~/robot_description:=/robot_description"],
            env=_env(), stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        for ctrl in ("joint_state_broadcaster", "manipulator_controller"):
            subprocess.run(["ros2", "run", "controller_manager", "spawner", ctrl, "-c", "/controller_manager",
                            "--controller-manager-timeout", "60"],
                           env=_env(), stdout=log, stderr=subprocess.STDOUT, check=True, timeout=120)
        yield fake
    finally:
        _stop(procs)
        log.close()
        fake.close()


def _send_goal_j1(target_j1_rad, start_rad, duration_s):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration

    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=DOMAIN)
    try:
        node = Node("audit_a013_client", context=ctx)
        client = ActionClient(node, FollowJointTrajectory, "/manipulator_controller/follow_joint_trajectory")
        assert client.wait_for_server(timeout_sec=30), "JTC action server not up"
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = list(start_rad)
        pt.positions[0] = target_j1_rad
        pt.velocities = [0.0] * 6
        pt.time_from_start = Duration(sec=int(duration_s), nanosec=int((duration_s % 1) * 1e9))
        goal.trajectory.points = [pt]
        from rclpy.executors import SingleThreadedExecutor
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        fut = client.send_goal_async(goal)
        ex.spin_until_future_complete(fut, timeout_sec=30)
        handle = fut.result()
        assert handle is not None and handle.accepted, "goal rejected"
        res = handle.get_result_async()
        ex.spin_until_future_complete(res, timeout_sec=duration_s + 20)
        assert res.done(), "trajectory did not finish"
        node.destroy_node()
        return res.result().result.error_code
    finally:
        rclpy.shutdown(context=ctx)


def test_restarting_tp_after_jog_does_not_drive_to_stale_target(stack):
    fake = stack
    deadline = time.monotonic() + 30
    while fake.gets == 0 and time.monotonic() < deadline:
        time.sleep(0.2)
    assert fake.gets > 0, "FanucHw never connected to the fake controller"
    time.sleep(1.0)
    start_deg = fake.joints()
    start_rad = [math.radians(v) for v in start_deg]  # J2=0 -> FANUC J3 convention irrelevant

    # 1) normal ROS motion: J1 0 -> +20 deg (point A), ROS2.TP running
    code = _send_goal_j1(math.radians(20.0), start_rad, 2.0)
    time.sleep(1.5)
    at_a = fake.joints()
    print("JTC result", code, "arm after goal (A):", [round(v, 2) for v in at_a])
    assert abs(at_a[0] - 20.0) < 0.5, f"setup failed: arm did not reach A, joints {at_a}"

    # 2) operator aborts ROS2.TP and jogs J1 to -10 deg (point B); R[1] stays 1, ROS stack untouched
    fake.tp_running = False
    b = list(at_a)
    b[0] = -10.0
    fake.jog_to(b)
    t_jog = time.monotonic()
    time.sleep(2.0)  # ~50 write() cycles at 25-50 Hz
    writes_after_jog = [v for t, v in fake.pr_log if t > t_jog + 0.5]
    assert writes_after_jog, "driver stopped writing PR (unexpected)"
    last_pr = writes_after_jog[-1]
    print(f"after jog to B: {len(writes_after_jog)} PR[{CMD_PR}] writes, last PR = {last_pr}, "
          f"measured = {[round(v, 2) for v in fake.joints()]}")

    # 3) operator restarts ROS2.TP; no ROS goal is sent
    fake.tp_running = True
    time.sleep(1.5)
    after_restart = fake.joints()
    moved = abs(after_restart[0] - b[0])
    summary = (f"PR[{CMD_PR}] J1 while arm at B(-10): {last_pr[0]:.2f} deg; "
               f"arm J1 after TP restart without any ROS goal: {after_restart[0]:.2f} deg "
               f"(moved {moved:.2f} deg)")
    print(summary)
    (LOGS / "verify_A-013_result.txt").write_text(
        summary + f"\nPR writes after jog (first 3): {writes_after_jog[:3]}\n"
        f"fake status: {fake.ctrl.status_line()}\n")

    assert abs(last_pr[0] - b[0]) < 1.0, (
        f"driver keeps commanding stale target A in PR[{CMD_PR}] (J1={last_pr[0]:.2f}) while the arm "
        f"is at B (J1={b[0]:.2f}); " + summary)
    assert moved < 1.0, "restarting ROS2.TP moved the arm with no ROS goal: " + summary

    # 4) a new ROS goal after the jog is followed again, starting from B (not from stale A)
    code = _send_goal_j1(math.radians(0.0), [math.radians(v) for v in fake.joints()], 2.0)
    time.sleep(1.5)
    at_c = fake.joints()
    print("JTC result", code, "arm after new goal (C):", [round(v, 2) for v in at_c])
    assert abs(at_c[0] - 0.0) < 0.5, f"new goal after the jog was not followed, joints {at_c}"
