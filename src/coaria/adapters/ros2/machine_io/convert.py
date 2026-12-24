"""ROS message conversions of the machine I/O contract (docs/machine_io.md §5, §7).

Needs the ROS message packages (sensor_msgs, geometry_msgs, tf2_msgs; coaria_io_msgs for the
info message, imported lazily). Used on both sides: the SIM bridge turns `SensorFrame`s into
standard sensor messages; algorithm-side nodes turn them back into `SensorFrame`s (Core type)
for the controller and the samples. No ground truth passes here.

| sensor type   | topic                                | message                                   |
|---------------|--------------------------------------|-------------------------------------------|
| gnss          | <ns>/sensors/gnss/<name>             | sensor_msgs/NavSatFix                     |
| imu           | <ns>/sensors/imu/<name>              | sensor_msgs/Imu                           |
| joint_encoder | <ns>/sensors/joint/<name>            | sensor_msgs/JointState (name = the joint) |
| wheel_speed   | <ns>/sensors/wheel_speed/<name>      | geometry_msgs/TwistWithCovarianceStamped  |
| gnss_heading  | <ns>/sensors/gnss_heading/<name>     | sensor_msgs/Imu (orientation only)        |
| gnss_velocity | <ns>/sensors/gnss_velocity/<name>    | geometry_msgs/TwistWithCovarianceStamped  |
| track_speed   | <ns>/sensors/track_speed/<name>      | geometry_msgs/TwistWithCovarianceStamped  |

header.stamp = ACQUISITION time (simulation clock), header.frame_id = the sensor's frame_id.
Standard messages carry no epoch: a node attributes them to the epoch of the latest
`MachineFeedback` / `SensorSync` (after a reset, frames of the old epoch may arrive for up to
one period; the samples reset on the epoch change).

NavSatFix: fix none -> STATUS_NO_FIX, single -> STATUS_FIX, rtk_float / rtk_fixed ->
STATUS_GBAS_FIX (the two are not distinguishable in NavSatFix; the covariance tells). The
reverse mapping gives fix 0 / 1 / 2.

gnss_heading (optional): `Imu.orientation` = the sensor frame's orientation in the map
(ENU) built from yaw and pitch with roll 0 (roll is not observable from two antennas);
orientation_covariance diagonal = (UNMEASURED_VAR, var_pitch, var_yaw); angular velocity and
linear acceleration absent (covariance[0] = -1, REP-145). The reverse mapping reads yaw and
pitch back from the quaternion (roll assumed 0).
gnss_velocity (optional): `twist.linear` = antenna velocity in the map ENU axes (not in
header.frame_id's axes; header.frame_id names the antenna, as for the other sensors),
covariance diagonal (var_e, var_n, var_u, UNMEASURED_VAR x 3 for the angular part).
track_speed (crawler site machines): as wheel_speed (`twist.linear.x` = the track's
surface speed, covariance[0] = std**2); the side is the sensor's (suite / MachineIoInfo).
`info_msg` without a profile (a site machine suite on joint-level commands):
profile_id / profile_sha256 / profile_kind empty, command_hz / ttl_ns 0, raw_* = the command
topic's schema (`schema`, e.g. the joint converter's).
"""
from __future__ import annotations

import math
from collections.abc import Mapping

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, TwistStamped, TwistWithCovarianceStamped
from sensor_msgs.msg import Imu, JointState, NavSatFix, NavSatStatus
from tf2_msgs.msg import TFMessage

from coaria.adapters.ros2.topic_map import SENSOR_TOPIC_KIND
from coaria.core.contracts import ClockDomain, SensorFrame, Stamp
from coaria.core.machine_io import ActuationProfile
from coaria.core.sensors import PAYLOAD_SIZE, SensorSpec, SensorSuite
from coaria.machine_io.intent_book import IntentBook

TOPIC_KIND = SENSOR_TOPIC_KIND  # shared with the ROS-free topic_map
MSG_TYPES = {"gnss": NavSatFix, "imu": Imu, "joint_encoder": JointState,
             "wheel_speed": TwistWithCovarianceStamped, "gnss_heading": Imu,
             "gnss_velocity": TwistWithCovarianceStamped,
             "track_speed": TwistWithCovarianceStamped}
UNMEASURED_VAR = 1.0e6  # variance of a component the sensor does not measure (rad^2 / ...)
_FIX_TO_STATUS = {0: NavSatStatus.STATUS_NO_FIX, 1: NavSatStatus.STATUS_FIX,
                  2: NavSatStatus.STATUS_GBAS_FIX, 3: NavSatStatus.STATUS_GBAS_FIX}
_STATUS_TO_FIX = {NavSatStatus.STATUS_NO_FIX: 0.0, NavSatStatus.STATUS_FIX: 1.0,
                  NavSatStatus.STATUS_SBAS_FIX: 1.0, NavSatStatus.STATUS_GBAS_FIX: 2.0}
IMPLEMENT_JOINTS = {"boom": "boom_velocity", "bucket": "bucket_velocity"}


def ns_to_time(ns: int) -> Time:
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def time_to_ns(t) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


def produced(suite: SensorSuite) -> tuple[SensorSpec, ...]:
    """Sensors of the suite this contract produces (declared-only types excluded)."""
    return tuple(s for s in suite.sensors if s.supported)


def sensor_topic(ns: str, spec: SensorSpec) -> str:
    """`<ns>/sensors/<kind>/<name>`; ns like "/wheel_loader"."""
    try:
        kind = TOPIC_KIND[spec.type]
    except KeyError:
        raise ValueError(f"sensor {spec.name}: type {spec.type} has no ROS topic") from None
    return f"{ns.rstrip('/')}/sensors/{kind}/{spec.name}"


# ---------------------------------------------------------------------------- frames -> msgs
def frame_to_msg(frame: SensorFrame, spec: SensorSpec):
    p = frame.payload
    if len(p) != PAYLOAD_SIZE[spec.type]:
        raise ValueError(f"sensor {spec.name}: payload of {len(p)} values, expected "
                         f"{PAYLOAD_SIZE[spec.type]}")
    stamp = ns_to_time(frame.stamp.ns)
    if spec.type == "gnss":
        m = NavSatFix()
        m.status.status = _FIX_TO_STATUS[round(p[3])]
        m.status.service = NavSatStatus.SERVICE_GPS
        m.latitude, m.longitude, m.altitude = float(p[0]), float(p[1]), float(p[2])
        cov = [0.0] * 9
        cov[0], cov[4], cov[8] = float(p[4]), float(p[5]), float(p[6])  # E, N, U
        m.position_covariance = cov
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    elif spec.type == "imu":
        m = Imu()
        qx, qy, qz, qw = (float(v) for v in p[:4])
        if qx == qy == qz == qw == 0.0:
            m.orientation_covariance[0] = -1.0  # no orientation (REP-145)
        else:
            m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = qx, qy, qz, qw
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v)
                                                                             for v in p[4:7])
        a = m.linear_acceleration
        a.x, a.y, a.z = (float(v) for v in p[7:10])
        # diagonal covariances from the noise model (per-sample std; 0 = not modelled)
        n = spec.noise
        gv, av = n.get("gyro_std") ** 2, n.get("accel_std") ** 2
        m.angular_velocity_covariance = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        m.linear_acceleration_covariance = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]
        if m.orientation_covariance[0] != -1.0:
            ov = n.get("orientation_std") ** 2
            m.orientation_covariance = [ov, 0.0, 0.0, 0.0, ov, 0.0, 0.0, 0.0, ov]
    elif spec.type == "joint_encoder":
        m = JointState()
        m.name = [str(spec.param("joint"))]
        m.position = [float(p[0])]
    elif spec.type in ("wheel_speed", "track_speed"):
        m = TwistWithCovarianceStamped()
        m.twist.twist.linear.x = float(p[0])
        std = spec.noise.std[0] if spec.noise.std else 0.0
        m.twist.covariance[0] = float(std * std)
    elif spec.type == "gnss_heading":
        m = Imu()
        yaw, pitch = float(p[0]), float(p[1])
        cy, sy, cp, sp = (math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2),
                          math.sin(pitch / 2))
        o = m.orientation  # q = q_yaw * q_pitch (roll 0)
        o.x, o.y, o.z, o.w = -sy * sp, cy * sp, sy * cp, cy * cp
        m.orientation_covariance = [UNMEASURED_VAR, 0.0, 0.0, 0.0, float(p[3]), 0.0,
                                    0.0, 0.0, float(p[2])]
        m.angular_velocity_covariance[0] = -1.0
        m.linear_acceleration_covariance[0] = -1.0
    elif spec.type == "gnss_velocity":
        m = TwistWithCovarianceStamped()
        lin = m.twist.twist.linear
        lin.x, lin.y, lin.z = float(p[0]), float(p[1]), float(p[2])
        cov = [0.0] * 36
        cov[0], cov[7], cov[14] = float(p[3]), float(p[4]), float(p[5])
        cov[21] = cov[28] = cov[35] = UNMEASURED_VAR
        m.twist.covariance = cov
    else:
        raise ValueError(f"sensor {spec.name}: type {spec.type} has no ROS message")
    m.header.stamp = stamp
    m.header.frame_id = spec.frame_id
    return m


# ---------------------------------------------------------------------------- msgs -> frames
def msg_to_frame(msg, spec: SensorSpec, epoch: int) -> SensorFrame:
    """A received standard sensor message as the Core `SensorFrame` (epoch given by the
    caller, see the module doc)."""
    if spec.type == "gnss":
        cov = msg.position_covariance
        fix = _STATUS_TO_FIX.get(msg.status.status, 0.0)
        payload = (msg.latitude, msg.longitude, msg.altitude, fix, cov[0], cov[4], cov[8])
    elif spec.type == "imu":
        o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        q = ((0.0, 0.0, 0.0, 0.0) if msg.orientation_covariance[0] == -1.0
             else (o.x, o.y, o.z, o.w))
        payload = (*q, w.x, w.y, w.z, a.x, a.y, a.z)
    elif spec.type == "joint_encoder":
        if len(msg.position) != 1:
            raise ValueError(f"sensor {spec.name}: JointState with {len(msg.position)} "
                             "positions, expected 1")
        if list(msg.name) != [str(spec.param("joint"))]:
            raise ValueError(f"sensor {spec.name}: JointState names {list(msg.name)}, expected "
                             f"[{spec.param('joint')!r}]")
        payload = (msg.position[0],)
    elif spec.type in ("wheel_speed", "track_speed"):
        payload = (msg.twist.twist.linear.x,)
    elif spec.type == "gnss_heading":
        o, cov = msg.orientation, msg.orientation_covariance
        yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y), 1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (o.w * o.y - o.z * o.x))))
        payload = (yaw, pitch, cov[8], cov[4])
    elif spec.type == "gnss_velocity":
        lin, cov = msg.twist.twist.linear, msg.twist.covariance
        payload = (lin.x, lin.y, lin.z, cov[0], cov[7], cov[14])
    else:
        raise ValueError(f"sensor {spec.name}: type {spec.type} has no ROS message")
    payload = tuple(float(v) for v in payload)
    return SensorFrame(spec.name, Stamp(time_to_ns(msg.header.stamp), ClockDomain.SIM,
                                        int(epoch)),
                       spec.frame_id, spec.encoding, (len(payload),), "float64", "cpu",
                       payload)


# ---------------------------------------------------------------------------- info / tf
def info_msg(profile: ActuationProfile | None, suite: SensorSuite, interface_version: str,
             ns: str, stamp_ns: int = 0, schema=None, topic_map=None):
    """`profile` None: no profile fields; raw_* from `schema` (the command
    topic's schema), which is then required. `topic_map` ({COARIA name: target}, the
    bridge's active remap rules): `sensor_topics` lists the names in the ROS graph."""
    from coaria_io_msgs.msg import MachineIoInfo
    m = MachineIoInfo()
    m.header.stamp = ns_to_time(stamp_ns)
    m.header.frame_id = "map"
    m.interface_version = interface_version
    if profile is None and schema is None:
        raise ValueError("info_msg without a profile needs the command schema")
    m.profile_id = profile.schema_id if profile is not None else ""
    m.profile_sha256 = profile.sha256 if profile is not None else ""
    m.profile_kind = profile.kind.value if profile is not None else ""
    m.suite_id = suite.full_id
    m.suite_sha256 = suite.sha256
    d = suite.datum
    m.datum_lat_deg, m.datum_lon_deg, m.datum_alt_m = d.lat_deg, d.lon_deg, d.alt_m
    m.command_hz = profile.command_hz if profile is not None else 0
    m.ttl_ns = profile.ttl_ns if profile is not None else 0
    raw = profile.raw if profile is not None else schema
    m.raw_names = [c.name for c in raw.inputs]
    m.raw_units = [c.unit for c in raw.inputs]
    m.raw_lo = [float(c.lo) for c in raw.inputs]
    m.raw_hi = [float(c.hi) for c in raw.inputs]
    m.raw_neutral = [float(v) for v in raw.neutral_inputs()]
    m.raw_fallback = [float(v) for v in raw.fallback_inputs()]
    m.raw_output_names = [c.name for c in raw.outputs]
    sensors = produced(suite)
    m.sensor_names = [s.name for s in sensors]
    m.sensor_types = [s.type for s in sensors]
    tm = topic_map or {}
    m.sensor_topics = [tm.get(t, t) for t in (sensor_topic(ns, s) for s in sensors)]
    return m


def tf_static_for(suite: SensorSuite) -> TFMessage:
    """Mounts of the produced sensors: logical link frame (e.g. `rear_body`) -> frame_id.

    The logical link frames themselves are NOT published by the simulator (their pose in the
    map is ground truth); a localizer publishes e.g. map -> rear_body. Frame names are not
    namespaced: one machine per ROS domain (multi-machine frame prefixes are an open item).
    A sensor reported in its mount link's own frame (frame_id == mount.link, e.g. the site
    machines' track / wheel speed in base_link) has no transform to publish."""
    out = TFMessage()
    for s in suite.mount_frames():  # no joint encoders, no frame_id == mount.link (identity)
        t = TransformStamped()
        t.header.frame_id = s.mount.link
        t.child_frame_id = s.frame_id
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            (float(v) for v in s.mount.xyz)
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = (float(v) for v in s.mount.quat_xyzw)
        out.transforms.append(t)
    return out


# ---------------------------------------------------------------------------- intent entries
def twist_to_intent(msg: TwistStamped, now_ns: int, book: IntentBook) -> bool:
    """`<ns>/intent/twist`: linear.x (m/s) and angular.z (rad/s); any other non-zero
    component is refused (counted), never ignored."""
    t = msg.twist
    if any(v != 0.0 for v in (t.linear.y, t.linear.z, t.angular.x, t.angular.y)):
        return book.reject("shape", "twist with components other than linear.x / angular.z")
    return book.put_drive(t.linear.x, t.angular.z, time_to_ns(msg.header.stamp), now_ns)


def joint_state_to_implement(msg: JointState, now_ns: int, book: IntentBook,
                             q_meas: Mapping[str, float]) -> bool:
    """`<ns>/intent/implement`: name in {boom, bucket}; velocity (rad/s) when given, else
    position (rad) -> rate = implement_position_kp * (position - measured angle), with the
    measured angle from the machine's own joint encoders."""
    names = list(msg.name)
    if not names or len(set(names)) != len(names) or not set(names) <= set(IMPLEMENT_JOINTS):
        return book.reject("shape", f"implement names {names} (allowed: boom, bucket)")
    rates: dict[str, float] = {}
    if len(msg.velocity) == len(names):
        rates = {n: float(v) for n, v in zip(names, msg.velocity, strict=True)}
    elif len(msg.position) == len(names):
        kp = book.timing.implement_position_kp
        for n, pos in zip(names, msg.position, strict=True):
            if n not in q_meas:
                return book.reject("shape", f"position for {n} but no measured {n} angle")
            rates[n] = kp * (float(pos) - q_meas[n])
            lim = book.schema.inputs[book.schema.input_index(IMPLEMENT_JOINTS[n])]
            rates[n] = min(max(rates[n], lim.lo), lim.hi)  # P output limited to the schema
    else:
        return book.reject("shape", "implement entry needs velocity or position per name")
    return book.put_implement(rates.get("boom"), rates.get("bucket"),
                              time_to_ns(msg.header.stamp), now_ns)


__all__ = ["IMPLEMENT_JOINTS", "MSG_TYPES", "TOPIC_KIND", "UNMEASURED_VAR", "frame_to_msg", "info_msg",
           "joint_state_to_implement", "msg_to_frame", "ns_to_time", "produced",
           "sensor_topic", "tf_static_for", "time_to_ns", "twist_to_intent"]
