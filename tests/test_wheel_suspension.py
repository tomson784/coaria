"""Wheel suspension in the wheel-loader URDFs (coaria.robots.wheel_suspension)."""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.robots.kinematics import URDFKinematics
from coaria.robots.wheel_loader import MODELS
from coaria.robots.wheel_suspension import (
    add_wheel_suspension,
    spring,
    suspension_joints,
    wheel_mount,
)


def test_wheel_loader_urdf_has_a_spring_above_each_wheel(tmp_path):
    spec = MODELS["cad_wl"]
    base = spec._base_urdf_path(tmp_path, False).read_text()
    text = spec.urdf_path(tmp_path).read_text()
    assert len(suspension_joints(text)) == len(spec.wheel_joints)
    kb, ks = URDFKinematics(base), URDFKinematics(text)
    for j in spec.wheel_joints:
        wheel = kb.joints[j].child
        # q = 0: the geometry of the description; the mount is at the original wheel position
        assert np.allclose(ks.link_transform(wheel, {}), kb.link_transform(wheel, {}))
        assert np.allclose(wheel_mount(ks, j)[:3, 3], kb.joints[j].origin[:3, 3])
        # q > 0 compresses: the wheel moves up relative to the body
        up = ks.link_transform(wheel, {f"{j}_susp": 0.05})[2, 3] - ks.link_transform(wheel, {})[2, 3]
        assert abs(up - 0.05) < 1e-9
    k, c = spring(text, 4, spec.suspension)
    assert k > 0 and c > 0
    assert add_wheel_suspension(text, spec.wheel_joints) == text  # idempotent
