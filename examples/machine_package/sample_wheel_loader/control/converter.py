"""Joint converter of the sample wheel loader ([control] converter in coaria_machine.toml).

It uses COARIA's built-in wheel-loader sample unchanged (coaria.joint_io.samples.
wheel_loader_drive): `vehicle_speed` (m/s), `articulation_rate`, `boom_rate`, `bucket_rate`
(rad/s) -> one wheel spin for all four wheels and the three joint rates. Replace it with your
machine's own signal: copy that file here, change `schema` and `convert` (keep the fallback
converting to all zeros), and keep `make_converter(info)` as the factory.
"""
from coaria.joint_io.samples.wheel_loader_drive import WheelLoaderDriveSample


def make_converter(info):
    return WheelLoaderDriveSample(info)
