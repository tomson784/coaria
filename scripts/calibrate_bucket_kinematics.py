"""Print bucket edge height vs boom angle with level bucket floor (bucket = -boom).

  PYTHONPATH=src .venv/bin/python scripts/calibrate_bucket_kinematics.py cad_wl
  PYTHONPATH=src .venv/bin/python scripts/calibrate_bucket_kinematics.py sample_wheel_loader \
      --machine-file examples/machine_package/sample_wheel_loader

Columns: boom angle, cutting-edge x / z in the world (base link at the origin) and the T0
bucket capacity (m3, struck volume the ledger holds) in that attitude.
"""
import argparse

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.machines.package import add_machine_file_option, apply_machine_files

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("machine", nargs="?", default="cad_wl",
                help="machine: cad_wl (default) or a wheel-loader machine package (--machine-file)")
add_machine_file_option(ap)
a = ap.parse_args()
apply_machine_files(ap, a)
machine = a.machine
b = GenesisWheelLoaderBackend(GenesisWLConfig(model=machine, grain_pool=0))
b.connect()
r = b.robot
for boom in np.radians([-15, -10, -5, 0, 5, 10, 20, 30, 45, 60]):
    r.set_dofs_position(np.array([boom, -boom]), [b.boom_dof, b.bucket_dof])
    b._prev_edge = None
    b._update_bucket_state()
    e = b.gt.edge_pos
    print(f"{machine} boom {np.degrees(boom):6.1f} deg  edge x {e[0]:.2f} z {e[2]:.2f}  "
          f"capacity {b.terrain.bucket_capacity(b.spec.bucket, b._bucket_pose()):.2f} m3")
r.set_dofs_position(np.array([0.0, 0.6]), [b.boom_dof, b.bucket_dof])
print("curled 0.6 capacity", b.terrain.bucket_capacity(b.spec.bucket, b._bucket_pose()))
r.set_dofs_position(np.array([0.0, -0.8]), [b.boom_dof, b.bucket_dof])
print("dump -0.8 capacity", b.terrain.bucket_capacity(b.spec.bucket, b._bucket_pose()))
