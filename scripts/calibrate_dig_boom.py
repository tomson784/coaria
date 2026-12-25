"""Find the dig boom angle: front wheels loaded and bucket clear of the ground, standing still.

  PYTHONPATH=src .venv/bin/python scripts/calibrate_dig_boom.py cad_wl -0.02,0,0.01,0.02,0.04
  PYTHONPATH=src .venv/bin/python scripts/calibrate_dig_boom.py sample_wheel_loader \
      -0.1,-0.05,0,0.05 --machine-file examples/machine_package/sample_wheel_loader

For each boom angle the dig demo's prepare pose is held for 3 s (bucket floor tilted 0.06 rad
down, speed 0) and the vertical contact forces are read: front wheels, rear wheels, bucket. With
a too low boom the stiff boom servo plants the bucket and lifts the front wheels: the machine
then drives on its rear wheels only and drags the bucket (seen on a non-public model; the
measured values are not published). Pick the lowest angle whose bucket force is about 0 and
whose front wheels still carry their share (`dig_boom`); its `edge x` is `edge_x0`
(docs/extending/tutorial_own_machine.md).
"""
import argparse
import re
import sys

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig, _np
from coaria.machines.package import add_machine_file_option, apply_machine_files
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("machine", nargs="?", default="cad_wl",
                help="machine: cad_wl (default) or a wheel-loader machine package (--machine-file)")
ap.add_argument("booms", nargs="?", default="0,0.02,0.04,0.06", help="comma list (rad)")
add_machine_file_option(ap)
# the boom list may start with "-" (a negative angle): take it out before argparse
_NUM = re.compile(r"-?\d*\.?\d+(,-?\d*\.?\d+)*")
argv = sys.argv[1:]
nums = [x for x in argv if _NUM.fullmatch(x)]
a = ap.parse_args([x for x in argv if x not in nums])
apply_machine_files(ap, a)
machine = a.machine
booms = [float(x) for x in (nums[0] if nums else a.booms).split(",")]
be = GenesisWheelLoaderBackend(GenesisWLConfig(model=machine, material="soil", scenery=False,
                                               grain_pool=0))
be.connect()
r = be.robot
s = be.spec
# wheel order of WheelLoaderSpec: rear left, rear right, front left, front right
front = {r.get_joint(n).link.idx for n in s.wheel_joints[2:]}
rear = {r.get_joint(n).link.idx for n in s.wheel_joints[:2]}
bucket = {r.get_link(s.bucket_link).idx}
weight = float(np.sum(_np(r.get_mass()))) * 9.81 / 1e3  # kN
print(f"{machine}: weight {weight:.1f} kN, wheel radius {s.wheel_radius} m, spawn height "
      f"{s.spawn_height} m")
print(f"{'boom':>7} {'front kN':>9} {'rear kN':>8} {'bucket kN':>10} {'front z':>8} "
      f"{'edge x':>7} {'edge z':>7}")
rows = []
for b in booms:
    obs = be.reset()
    pol = WheelLoaderDigPolicy(5 * be.tick_ns, DigParams(dig_boom=b, approach_speed=0.0))
    pol.reset()
    for _ in range(60):  # 3 s: prepare pose, then hold still
        be.send_action(pol.act(obs))
        obs = be.step(5)
    c = r.get_contacts()
    la, lb, f = _np(c["link_a"]), _np(c["link_b"]), _np(c["force_a"])

    def fz(links, la=la, lb=lb, f=f):
        return sum(abs(f[i][2]) for i in range(len(la))
                   if int(la[i]) in links or int(lb[i]) in links) / 1e3
    g = be.ground_truth()
    zf = np.mean([_np(r.get_joint(n).link.get_pos())[2] for n in s.wheel_joints[2:]])
    row = (b, fz(front), fz(rear), fz(bucket), zf, g.edge_pos[0] - g.base_pos[0], g.edge_pos[2])
    rows.append(row)
    print(f"{row[0]:+7.3f} {row[1]:9.1f} {row[2]:8.1f} {row[3]:10.1f} {row[4]:8.3f} "
          f"{row[5]:7.2f} {row[6]:7.3f}")
be.disconnect()
# the lowest angle with the bucket off the ground (< 1 % of the weight on it) and the front
# wheels carrying at least 20 % of the weight
ok = [x for x in rows if x[3] < 0.01 * weight and x[1] > 0.2 * weight]
if ok:
    b = min(ok, key=lambda x: x[0])
    print(f"suggested: dig_boom = {b[0]:.3f}  edge_x0 = {b[5]:.2f}  (lowest angle with bucket "
          "< 1 % and front wheels > 20 % of the weight)")
else:
    print("no tested angle has the bucket off the ground with loaded front wheels: test higher "
          "angles (bucket on the ground) or check the wheel / spawn values (front wheels light)")
