"""scripts/ros2_simple_teleop.sh up --viewer (docs/ros2.md §19): which compose overrides and
bridge arguments the script picks. COARIA_TELEOP_PRINT=1 prints them and starts nothing (no
Docker needed); COARIA_TELEOP_WSL=0|1 replaces the WSL detection."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "ros2_simple_teleop.sh"
BASE = "docker/compose.ros2-simple-teleop.yaml"
VIEWER = "docker/compose.ros2-simple-teleop.viewer.yaml"
XAUTH = "docker/compose.ros2-simple-teleop.viewer.xauth.yaml"
WSLG = "docker/compose.ros2-simple-teleop.viewer.wslg.yaml"
GPU = "docker/compose.ros2-simple-teleop.viewer.wsl-gpu.yaml"

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")
X11 = Path("/tmp/.X11-unix").is_dir()
needs_x11 = pytest.mark.skipif(not X11, reason="no /tmp/.X11-unix here (e.g. in a container)")


def run(args, tmp_path, **env):
    e = {k: v for k, v in os.environ.items()
         if k not in ("DISPLAY", "XAUTHORITY", "WAYLAND_DISPLAY", "COARIA_MACHINE_DIR")}
    e.update(HOME=str(tmp_path), COARIA_TELEOP_PRINT="1", **env)
    r = subprocess.run(["bash", str(SCRIPT), "up", *args], capture_output=True, text=True,
                       env=e, cwd=ROOT, timeout=30, check=False)
    out = dict(line.split(": ", 1) for line in r.stdout.splitlines() if ": " in line)
    return r.returncode, out, r.stderr


def files(out):
    return [w for w in out["compose"].split() if w.endswith(".yaml")]


def test_default_has_no_viewer(tmp_path):
    rc, out, _ = run(["cad_backhoe"], tmp_path, DISPLAY=":0", COARIA_TELEOP_WSL="1")
    assert rc == 0 and files(out) == [BASE]
    assert "--viewer" not in out["bridge"].split()


@needs_x11
def test_viewer_generic_x11(tmp_path):
    rc, out, _ = run(["--viewer", "cad_wl", "--scenario", "flat"], tmp_path, DISPLAY=":1",
                     COARIA_TELEOP_WSL="0")
    assert rc == 0 and files(out) == [BASE, VIEWER]
    b = out["bridge"].split()
    assert b[-1] == "--viewer" and "--scenario" in b and b[b.index("--model") + 1] == "cad_wl"


@needs_x11
def test_viewer_with_xauthority(tmp_path):
    xa = tmp_path / "xauth"
    xa.write_text("")
    rc, out, _ = run(["--viewer", "cad_dozer"], tmp_path, DISPLAY=":0", XAUTHORITY=str(xa),
                     COARIA_TELEOP_WSL="0")
    assert rc == 0 and files(out) == [BASE, VIEWER, XAUTH]


@needs_x11
def test_viewer_wsl_and_gpu(tmp_path):
    if not Path("/mnt/wslg").is_dir():
        pytest.skip("WSLg overlay needs /mnt/wslg")
    rc, out, _ = run(["--viewer", "cad_backhoe"], tmp_path, DISPLAY=":0", COARIA_TELEOP_WSL="1")
    assert rc == 0 and files(out) == [BASE, VIEWER, WSLG]
    if Path("/dev/dxg").exists():
        rc, out, _ = run(["--viewer", "--wsl-gpu", "cad_backhoe"], tmp_path, DISPLAY=":0",
                         COARIA_TELEOP_WSL="1")
        assert rc == 0 and files(out) == [BASE, VIEWER, WSLG, GPU]


def test_refusals(tmp_path):
    rc, out, err = run(["--viewer", "cad_backhoe"], tmp_path, COARIA_TELEOP_WSL="0")
    assert rc == 2 and "DISPLAY is not set" in err and not out
    rc, _, err = run(["--wsl-gpu", "cad_backhoe"], tmp_path, DISPLAY=":0")
    assert rc == 2 and "with --viewer" in err
    rc, _, err = run(["--viewer", "--wsl-gpu", "cad_backhoe"], tmp_path, DISPLAY=":0",
                     COARIA_TELEOP_WSL="0")
    assert rc == 2 and ("WSL2 only" in err if X11 else "/tmp/.X11-unix does not exist" in err)


def test_overrides_keep_network_none():
    """The overrides touch the bridge only and never its network or ROS domain."""
    for f in (VIEWER, XAUTH, WSLG, GPU):
        text = (ROOT / f).read_text()
        body = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))
        assert "network" not in body and "ROS_DOMAIN_ID" not in body and "ipc" not in body
        assert "  bridge:" in body and "relay:" not in body and "shell:" not in body
