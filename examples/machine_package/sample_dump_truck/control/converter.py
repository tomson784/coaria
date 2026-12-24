"""Joint converter of the sample dump truck ([control] converter in coaria_machine.toml).

It uses COARIA's built-in skid-steer sample unchanged (coaria.joint_io.samples.
skid_steer_drive): `vehicle_speed` (m/s), `yaw_rate` (rad/s, left positive) and
`bed_joint_rate` (rad/s, negative tips the bed up) -> left / right wheel spins and the bed rate.
Replace it with your machine's own signal: copy that file here, change `schema` and `convert`
(keep the fallback converting to all zeros), and keep `make_converter(info)` as the factory.
"""
from coaria.joint_io.samples.skid_steer_drive import SkidSteerDriveSample


def make_converter(info):
    return SkidSteerDriveSample(info)
