"""A-025: fanuc_eth_ip must not read out of bounds or dereference a null session when the
controller answers with a CIP error (no data) or cannot be reached.

Before the fix it never checked the CIP general status or the payload length:
get_current_joint_pos() built j_val from an EMPTY reply (garbage joints or a segfault of
ros2_control_node) and an unreachable IP left si_ null for the next call to dereference.

Contract now (fanuc_eth_ip.hpp): the ctor never throws and connected() says whether the session
opened; get_current_joint_pos()/get_current_pose() return an empty vector, read_register()
returns -1 and the writes return false on any failed request. FanucHw turns those into
CallbackReturn::ERROR / return_type::ERROR.

The test compiles the production source fanuc_eth_ip/src/fanuc_eth_ip.cpp with a tiny harness
and -D_GLIBCXX_ASSERTIONS (bounds-checked operator[]) and runs it against the repo's fake
EtherNet/IP controller (tools/fake_fanuc_controller.py) wrapped to return a CIP error for the
probed path. The fake binds a private loopback address (127.0.0.x) on the fixed port 44818.

Run:
  taskset -c 0,1 nice -n 19 prlimit --as=4000000000 -- python3 -m pytest -q \
      tools/test_audit_A025_eip_cip_error.py
"""
import importlib.util
import shutil
import socketserver
import subprocess
import threading
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
PKG = HERE.parent / "fanuc_eth_ip"
SRC = PKG / "src" / "fanuc_eth_ip.cpp"
INC = PKG / "include"
PORT = 44818  # 0xAF12, hard-coded in fanuc_eth_ip ctor
CIP_RESOURCE_UNAVAILABLE = 0x02

pytestmark = pytest.mark.skipif(
    shutil.which("g++") is None or not Path("/usr/local/lib/libEIPScanner.so").exists(),
    reason="g++ or EIPScanner not available",
)

HARNESS = r"""
#include <fanuc_eth_ip/fanuc_eth_ip.hpp>
#include <cstdio>
#include <cstring>
#include <exception>
int main(int argc, char** argv) {
  const char* ip = argv[1];
  const char* mode = argv[2];
  try {
    fanuc_eth_ip d(ip);
    std::printf("CONNECTED %d\n", d.connected() ? 1 : 0);
    if (!std::strcmp(mode, "joints")) {
      auto j = d.get_current_joint_pos();
      std::printf("RETURNED %zu values:", j.size());
      for (double v : j) std::printf(" %g", v);
      std::printf("\n");
    } else if (!std::strcmp(mode, "register")) {
      int v = d.read_register(1);
      std::printf("RETURNED R[1]=%d\n", v);
    } else if (!std::strcmp(mode, "write")) {
      bool r = d.write_register(1, 1);
      bool p = d.write_pos_register({0, 0, 0, 0, 0, 0}, 2);
      std::printf("WROTE R=%d PR=%d\n", r ? 1 : 0, p ? 1 : 0);
    }
  } catch (const std::exception& e) {
    std::printf("THREW %s\n", e.what());
  }
  std::fflush(stdout);
  return 0;
}
"""


def _load_fake():
    spec = importlib.util.spec_from_file_location("fake_fanuc_controller_a025", HERE / "fake_fanuc_controller.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class ErrorFake:
    """Fake R-30iB that answers GET 0x7E (joints) and GET 0x6B (registers) with a CIP error, no data."""

    def __init__(self, host):
        fake = _load_fake()
        self.ctrl = fake.Controller([10.0, 20.0, -5.0, 0.0, 30.0, 0.0], 60.0, 5.0, target_pr=2)
        orig = fake.handle_cip

        def erroring(ctrl, request):
            service, words = request[0], request[1]
            try:
                p = fake.parse_path(request[2:2 + 2 * words])
            except ValueError:
                p = {}
            if service == fake.GET_ATTRIBUTE_SINGLE and p.get("class") in (0x7E, 0x6B):
                return service, CIP_RESOURCE_UNAVAILABLE, b""
            return orig(ctrl, request)

        fake.handle_cip = erroring
        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.server = socketserver.ThreadingTCPServer((host, PORT), fake.make_handler(self.ctrl))
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.server.shutdown()
        self.server.server_close()


def _free_loopback():
    import socket
    for last in range(61, 120):
        host = f"127.0.0.{last}"
        s = socket.socket()
        try:
            s.bind((host, PORT))
            return host
        except OSError:
            continue
        finally:
            s.close()
    pytest.skip("no free 127.0.0.x:44818")


def _build(tmp_path, source, name):
    harness = tmp_path / "harness.cpp"
    harness.write_text(HARNESS)
    exe = tmp_path / name
    cmd = ["g++", "-std=c++17", "-g", "-O0", "-D_GLIBCXX_ASSERTIONS",
           "-w", str(harness), str(source), f"-I{INC}", "-I/usr/local/include",
           "-I/usr/local/include/EIPScanner", "-L/usr/local/lib", "-Wl,-rpath,/usr/local/lib",
           "-lEIPScanner", "-o", str(exe)]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stderr
    return exe


def _run(exe, host, mode):
    env = {"PATH": "/usr/bin:/bin"}
    r = subprocess.run([str(exe), host, mode], capture_output=True, text=True, timeout=60, env=env)
    return r.returncode, r.stdout + r.stderr


def _check(rc, out, what, expected):
    print(f"--- {what}: rc={rc}\n{out[-3000:]}")
    assert rc == 0, f"{what}: driver crashed (rc={rc}) instead of reporting the error"
    assert "THREW" not in out, f"{what}: driver threw; the contract is return values, not exceptions"
    for line in expected:
        assert line in out, f"{what}: expected {line!r}"


@pytest.fixture(scope="module")
def exe(tmp_path_factory):
    return _build(tmp_path_factory.mktemp("a025"), SRC, "harness")


def test_joint_read_on_cip_error_reply(exe):
    host = _free_loopback()
    with ErrorFake(host):
        rc, out = _run(exe, host, "joints")
    _check(rc, out, "get_current_joint_pos() on CIP error", ["CONNECTED 1", "RETURNED 0 values"])


def test_register_read_on_cip_error_reply(exe):
    host = _free_loopback()
    with ErrorFake(host):
        rc, out = _run(exe, host, "register")
    _check(rc, out, "read_register(1) on CIP error", ["CONNECTED 1", "RETURNED R[1]=-1"])


def test_unreachable_controller(exe):
    host = _free_loopback()  # nothing listens there
    rc, out = _run(exe, host, "joints")
    _check(rc, out, "ctor + get_current_joint_pos() with no controller",
           ["CONNECTED 0", "RETURNED 0 values"])


def test_writes_to_unreachable_controller_fail(exe):
    host = _free_loopback()
    rc, out = _run(exe, host, "write")
    _check(rc, out, "write_register/write_pos_register with no controller", ["CONNECTED 0", "WROTE R=0 PR=0"])
