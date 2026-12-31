"""Scripted demonstration controllers for the site machines (excavator, dozer, dump truck).

Inputs are the site `SiteState`: time, base pose, travel speed, joint angles (ideal
simulator values, sim-only: the pose is the exact base pose, not a GNSS fix),
plus the machine's own kinematic model and scenario knowledge given at construction (where
the pile / conveyor / dump spot is). No terrain or payload ground truth.
Outputs are the provisional `SiteDriveCommand` (rate commands), not the agreed contract.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from coaria.core.naming import module_aliases
from coaria.robots.site_commands import SiteDriveCommand, SiteState
from coaria.robots.site_machines import SiteMachineSpec


def _wrap(a: float) -> float:
    return (a + np.pi) % (2 * np.pi) - np.pi


class _Phased:
    # safety net: a phase that waits for a target ends at the latest after this many
    # seconds (the machine moves on instead of hanging); about 4x the longest phase of today's
    # runs (cad_dozer push, 15.7 s), so it does not change them. None: no timeout. Waits for a
    # dispatch signal (ExcavatorDigPolicy.dump_ready) are not cut short.
    phase_timeout: float | None = 60.0

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """Back to the start of the script, for a new episode."""
        self.phase = "start"
        self.phase_t = 0.0
        self.log: list[tuple[str, float]] = []
        self.timeouts: list[tuple[str, float]] = []  # (phase that timed out, time)
        self._last_t: float | None = None

    def _late(self, t: float) -> bool:
        """The current phase ran longer than `phase_timeout` (recorded when it fires)."""
        lim = self.phase_timeout
        if lim is None or self.phase_t <= lim:
            return False
        self.timeouts.append((self.phase, round(t, 2)))
        return True

    def _goto(self, ph: str, t: float) -> None:
        self.phase = ph
        self.phase_t = 0.0
        self.log.append((ph, round(t, 2)))

    def _tick(self, s: SiteState) -> float:
        dt = 0.0 if self._last_t is None else s.t - self._last_t
        self._last_t = s.t
        self.phase_t += dt
        return dt


# ---------------------------------------------------------------------------- excavator
class ExcavatorIK:
    """Planar IK in the boom plane: bucket pin (r, z) relative to the base (swing axis plane)
    from boom and arm; the bucket joint is commanded directly (relative to the arm)."""

    def __init__(self, spec: SiteMachineSpec) -> None:
        self.k = spec.kinematics()
        self.j = spec.joints
        self.pin_link = spec.tool.link if spec.tool is not None else "bucket_link"
        tip = spec.extra.get("tip_link")
        self.tip_link = tip if tip in {j.child for j in self.k.joints.values()} else None
        lim = [self.k.limits(self.j[r]) for r in ("boom", "arm", "bucket")]
        self.lo = np.array([v[0] for v in lim])
        self.hi = np.array([v[1] for v in lim])

    def fk(self, q: np.ndarray) -> tuple[np.ndarray | None, np.ndarray]:
        d = {self.j["boom"]: q[0], self.j["arm"]: q[1], self.j["bucket"]: q[2]}
        tip = self.k.link_transform(self.tip_link, d)[:3, 3][[0, 2]] if self.tip_link else None
        pin = self.k.link_transform(self.pin_link, d)[:3, 3]
        return tip, pin[[0, 2]]

    def solve(self, r: float, z: float, bucket: float, q0: np.ndarray) -> np.ndarray:
        q = np.array(q0, float)
        q[2] = 0.0
        target = np.array([r, z])
        for _ in range(30):
            _, pin = self.fk(q)
            e = target - pin
            if np.linalg.norm(e) < 1e-4:
                break
            J = np.zeros((2, 2))
            for i in range(2):
                dq = np.zeros(3)
                dq[i] = 1e-5
                J[:, i] = (self.fk(q + dq)[1] - pin) / 1e-5
            step = np.linalg.lstsq(J, e, rcond=None)[0]
            q[:2] = np.clip(q[:2] + np.clip(step, -0.3, 0.3), self.lo[:2], self.hi[:2])
        q[2] = float(np.clip(bucket, self.lo[2], self.hi[2]))
        return q


@dataclass
class ExcavatorScenario:
    pile_center: tuple[float, float] = (6.3, 0.0)
    pile_radius: float = 3.4
    pile_height: float = 1.9
    pile_top_radius: float = 0.9
    dig_azimuths: tuple[float, ...] = (0.0, -0.17, 0.17)
    dump_azimuth: float = 1.5
    dump_azimuths: tuple[float, ...] = ()  # per cycle (e.g. along a truck bed); default above
    dump_r: float = 5.4
    dump_z: float = 3.4
    depth0: float = 0.45
    depth_step: float = 0.35
    dig_r0: float = 6.6  # bucket pin radius at the start / end of the drag
    dig_r1: float = 3.7
    dig_speed: float = 0.8  # m/s of the pin along the drag
    # machine size: bucket-pin offsets above the surface scale with it (1.0: the default
    # geometry of this dataclass; cad_backhoe 0.55, cad_backhoe20 1.21)
    size: float = 1.0
    # bucket joint targets: drag start, drag end, curled, open (dump), home
    bucket_angles: tuple[float, float, float, float, float] = (0.25, 1.70, 2.45, -0.4, 2.2)
    home_rz: tuple[float, float] = (4.8, 2.4)  # bucket pin at the end
    # truck of the site plan (park pose + spec, `coaria.robots.clearance.TruckSite`; scenario
    # knowledge like the dump point, not a live pose): the swings keep the work links clear of
    # it (`ExcavatorDigPolicy`, docs/contacts.md). None: no clearance logic (unchanged cycle).
    truck: object | None = None


class ExcavatorDigPolicy(_Phased):
    """Repeated cycle: swing to dig azimuth -> penetrate -> drag (arm in, bucket curling) ->
    curl & lift -> swing to dump -> open bucket -> swing back. Joint targets from IK of the
    bucket-pin path, tracked with saturated rate commands.

    Truck clearance (`ExcavatorScenario.truck` set): in the
    swing phases (swing_dump, dump, to_dig, home) the machine's own collision model (CAD URDF
    link boxes, `coaria.robots.clearance.ExcavatorClearance`) is checked against the truck of
    the site plan, inflated by its margins:
    - target gate: a phase target that would meet the truck anywhere on the swing still to go
      (or half way there in joint space) is replaced by a via pose (bucket pin at least at the
      dump height, the reach pulled in until the whole swing range is clear, bucket curled);
      the phase target is taken once it is clear over the rest of the swing (swing_dump: the
      dump pose near the bed; to_dig / home: the low pose once the swing has left the truck);
    - swing gate: the swing is held (rate 0) while the current pose swung `CLEAR_LOOKAHEAD` rad
      further would meet the truck; boom / arm / bucket go on towards their target.
    The truck pose is planned in the base frame at the first state; it follows the machine's own
    base pose (`SiteState` x, y, yaw) when the base moves (a physical crawler slides / yaws
    under the swing reaction), never the truck's live pose.
    The dump phase keeps its pose (checked offline, tests/test_excavator_truck_clearance.py).
    penetrate / dig / curl track without the gates while the swing is within `CLEAR_NEAR` of
    the dig azimuth (always so after a normal to_dig); after a to_dig that ended by its timeout
    with the swing still away from the pile, they keep both gates (`clear_stats`
    "late_gated_ticks"), so a held swing never goes on low and ungated.
    Without a truck the cycle is the earlier one, unchanged."""

    CLEAR_LOOKAHEAD = 0.25  # rad of swing checked ahead of the current pose
    CLEAR_STEP = 0.08  # rad between the swing samples of a range check
    CLEAR_NEAR = 0.05  # rad: penetrate / dig / curl are gated while the swing is farther from az

    def __init__(self, spec: SiteMachineSpec, sc: ExcavatorScenario | None = None,
                 cycles: int = 3) -> None:
        self.spec, self.sc, self.cycles = spec, sc or ExcavatorScenario(), cycles
        self.ik = ExcavatorIK(spec)
        super().__init__()

    def reset(self) -> None:
        super().reset()
        self.cycle = 0
        # dispatch signal (e.g. "truck in place", from the fleet coordinator): a loaded bucket
        # is held at the curl pose until it is True
        self.dump_ready = True
        self.clear = None
        if self.sc.truck is not None:
            from coaria.robots.clearance import ExcavatorClearance
            self.clear = ExcavatorClearance(self.spec, self.sc.truck)
        self._via_cache: dict = {}
        self._base0: tuple[float, float, float] | None = None  # base pose at the first act()
        # truck clearance statistics: control ticks with the swing held / a via target
        self.clear_stats = {"swing_hold_ticks": 0, "via_ticks": 0, "checks": 0,
                            "late_gated_ticks": 0}

    def _surface(self, r: float) -> float:
        sc = self.sc
        d = abs(r - sc.pile_center[0])
        slope = max(sc.pile_radius - sc.pile_top_radius, 1e-6)
        return sc.pile_height * float(np.clip((sc.pile_radius - d) / slope, 0.0, 1.0))

    def _q_now(self, s: SiteState) -> np.ndarray:
        return np.array([s.joints["boom"], s.joints["arm"], s.joints["bucket"]])

    def _track(self, s: SiteState, q_t: np.ndarray, swing_t: float,
               gain: float = 2.5) -> SiteDriveCommand:
        rates = gain * (q_t - self._q_now(s))
        sw = gain * _wrap(swing_t - s.joints["swing"])
        return SiteDriveCommand(joint_rates={"boom": rates[0], "arm": rates[1],
                                             "bucket": rates[2], "swing": sw})

    # -- truck clearance (sc.truck set)
    def _base_motion(self, s: SiteState) -> None:
        """The truck of the site plan is in the base frame at the first state seen; follow the
        machine's own base pose since then (a physical crawler slides / yaws a little)."""
        if self._base0 is None:
            self._base0 = (s.x, s.y, s.yaw)
            return
        if (s.x, s.y, s.yaw) == self._base0:
            return
        from coaria.robots.clearance import _pose_T
        self.clear.set_base_motion(np.linalg.solve(_pose_T(s.x, s.y, s.yaw),
                                                   _pose_T(*self._base0)))

    def _depth(self, q: np.ndarray, swings) -> float:
        self.clear_stats["checks"] += 1
        return self.clear.depth({"boom": q[0], "arm": q[1], "bucket": q[2]}, swings)

    def _swing_range(self, sw: float, sw_t: float) -> np.ndarray:
        err = _wrap(sw_t - sw)
        n = max(2, int(abs(err) / self.CLEAR_STEP) + 2)
        return sw + err * np.linspace(0.0, 1.0, n)

    def _via(self, s: SiteState, sw_t: float) -> np.ndarray:
        """Via pose of this phase (cached): bucket pin at the dump height (then 0.2 / 0.4 x size
        higher), the reach from dump_r inwards in 0.1 x size steps, bucket curled, the first that
        is clear over the swing range from now to `sw_t`; else the least deep one."""
        key = (self.phase, self.cycle)
        if key in self._via_cache:
            return self._via_cache[key]
        sc, k = self.sc, self.sc.size
        b_curl = sc.bucket_angles[2]
        rng = self._swing_range(s.joints["swing"], sw_t)
        q0 = self._q_now(s)
        best, best_d = None, np.inf
        for dz in (0.0, 0.2 * k, 0.4 * k):
            z = sc.dump_z + dz
            q = q0
            for r in np.arange(sc.dump_r, 0.35 * sc.dump_r, -0.1 * k):
                q = self.ik.solve(float(r), z, b_curl, q)
                _, pin = self.ik.fk(q)
                if np.hypot(pin[0] - r, pin[1] - z) > 0.05 * k:  # not reachable
                    continue
                d = self._depth(q, rng)
                if d < best_d:
                    best, best_d = q, d
                if d <= 0.0:
                    self._via_cache[key] = q
                    return q
        self._via_cache[key] = best if best is not None else q0
        return self._via_cache[key]

    def _track_clear(self, s: SiteState, q_t: np.ndarray, swing_t: float,
                     gain: float = 2.5, keep_target: bool = False) -> SiteDriveCommand:
        """`_track` with the truck gates (class doc)."""
        sw = s.joints["swing"]
        q = self._q_now(s)
        q_go = q_t
        if not keep_target:
            rng = self._swing_range(sw, swing_t)
            if self._depth(q_t, rng) > 0.0 or self._depth(0.5 * (q + q_t), rng) > 0.0:
                q_go = self._via(s, swing_t)
                self.clear_stats["via_ticks"] += 1
        err = _wrap(swing_t - sw)
        sw_go = swing_t
        if abs(err) > 1e-3:
            ahead = sw + float(np.clip(err, -self.CLEAR_LOOKAHEAD, self.CLEAR_LOOKAHEAD)) \
                * np.array([0.5, 1.0])
            if self._depth(q, ahead) > 0.0:
                sw_go = sw
                self.clear_stats["swing_hold_ticks"] += 1
        return self._track(s, q_go, sw_go, gain)

    def _track_low(self, s: SiteState, q_t: np.ndarray, swing_t: float,
                   gain: float = 2.5) -> SiteDriveCommand:
        """penetrate / dig / curl: `_track`, or `_track_clear` while the swing is farther than
        `CLEAR_NEAR` from its target (truck set; class doc)."""
        if self.clear is not None and abs(_wrap(swing_t - s.joints["swing"])) > self.CLEAR_NEAR:
            self.clear_stats["late_gated_ticks"] += 1
            return self._track_clear(s, q_t, swing_t, gain)
        return self._track(s, q_t, swing_t, gain)

    def _close(self, s: SiteState, q_t: np.ndarray, swing_t: float, tol=0.04) -> bool:
        return bool(np.all(np.abs(self._q_now(s) - q_t) < tol)
                    and abs(_wrap(swing_t - s.joints["swing"])) < tol)

    def act(self, s: SiteState) -> SiteDriveCommand:
        self._tick(s)
        sc = self.sc
        k = sc.size
        b_dig0, b_dig1, b_curl, b_dump, b_home = sc.bucket_angles
        depth = sc.depth0 + sc.depth_step * self.cycle
        az = sc.dig_azimuths[self.cycle % len(sc.dig_azimuths)]
        q = self._q_now(s)
        ph = self.phase
        if ph == "start":
            self._goto("to_dig", s.t)
            ph = self.phase
        if self.clear is not None:
            self._base_motion(s)
        track = self._track if self.clear is None else self._track_clear
        if ph == "to_dig":
            q_t = self.ik.solve(sc.dig_r0, self._surface(sc.dig_r0 + 0.5 * k) + 1.3 * k, 0.0, q)
            if self._close(s, q_t, az, 0.05) or self._late(s.t):
                self._goto("penetrate", s.t)
            return track(s, q_t, az)
        if ph == "penetrate":
            z = self._surface(sc.dig_r0 + 0.6 * k) - depth + 0.9 * k
            q_t = self.ik.solve(sc.dig_r0 - 0.1 * k, z, b_dig0, q)
            if self._close(s, q_t, az, 0.05) or self.phase_t > 4.0:
                self._goto("dig", s.t)
            return self._track_low(s, q_t, az)
        if ph == "dig":
            L = sc.dig_r0 - 0.1 * k - sc.dig_r1
            f = min(self.phase_t * sc.dig_speed / L, 1.0)
            r = sc.dig_r0 - 0.1 * k - f * L
            z = max(self._surface(r + 0.6 * k) - depth + 0.9 * k - 0.2 * k * f, 0.6 * k)
            q_t = self.ik.solve(r, z, b_dig0 + (b_dig1 - b_dig0) * f, q)
            if f >= 1.0:
                self._goto("curl", s.t)
            return self._track_low(s, q_t, az, gain=4.0)
        if ph == "curl":
            q_t = self.ik.solve(sc.dig_r1 + 0.6 * k, self._surface(sc.dig_r1) + 1.8 * k, b_curl, q)
            if (self._close(s, q_t, az, 0.06) or self.phase_t > 4.0) and self.dump_ready:
                self._goto("swing_dump", s.t)
            return self._track_low(s, q_t, az)
        dump_az = sc.dump_azimuths[self.cycle % len(sc.dump_azimuths)] if sc.dump_azimuths \
            else sc.dump_azimuth
        if ph == "swing_dump":
            q_t = self.ik.solve(sc.dump_r, sc.dump_z, b_curl, q)
            if self._close(s, q_t, dump_az, 0.06) or self._late(s.t):
                self._goto("dump", s.t)
            return track(s, q_t, dump_az)
        if ph == "dump":
            q_t = self.ik.solve(sc.dump_r + 0.3 * k, sc.dump_z, b_dump, q)
            if self.phase_t > 3.0:
                self.cycle += 1
                self._goto("to_dig" if self.cycle < self.cycles else "home", s.t)
            if self.clear is not None:
                return self._track_clear(s, q_t, dump_az, gain=3.0, keep_target=True)
            return self._track(s, q_t, dump_az, gain=3.0)
        if ph == "home":
            q_t = self.ik.solve(*sc.home_rz, b_home, q)
            if self._close(s, q_t, 0.0, 0.05) or self._late(s.t):
                self._goto("done", s.t)
            return track(s, q_t, 0.0)
        return SiteDriveCommand()


@dataclass
class TrenchScenario(ExcavatorScenario):
    """`ExcavatorTrenchPolicy`; of the fields of `ExcavatorScenario` it uses the dump, the home
    pose and `size`."""
    depth: float = 1.0  # m, of the finished trench
    layer: float = 0.25  # m, how much deeper each cycle digs
    reach: tuple[float, float] = (8.0, 5.0)  # radius of the cutting edge at the ends of a drag
    lift_rz: tuple[float, float] = (5.6, 4.2)  # bucket pin above the ground, before the swing
    lift_speed: float = 0.5  # m/s straight up out of the trench
    # pitch of the bucket against the ground (rad): start and end of the drag, curled
    attitudes: tuple[float, float, float] = (-0.35, 0.0, 1.3)
    # the ground that can be dug: `terrain.dig_area.check_dig_area`, None: not checked
    area: tuple[float, float, float, float, float] | None = None


class ExcavatorTrenchPolicy(ExcavatorDigPolicy):
    """Digs a trench along x in front of a standing excavator, one layer per cycle, and dumps
    beside it. The path is that of the lowest point of the bucket, at a given pitch of the bucket:
    its back does not cut deeper than its edge, and it leaves the trench before the swing."""

    def __init__(self, spec: SiteMachineSpec, sc: TrenchScenario, cycles: int = 3) -> None:
        super().__init__(spec, sc, cycles)
        a = [self._pitch(self._tool_T(np.array([0.2, -0.3, b]))) for b in (0.0, 0.1)]
        self._sign = 1.0 if a[1] > a[0] else -1.0  # of the bucket joint in the pitch

    def check(self) -> None:
        """ValueError if the trench does not fit into the ground that can be dug; also at the
        first command."""
        sc = self.sc
        if sc.area is None:
            return
        x, y, length, width, _ = sc.area
        w = 0.5 * self.spec.tool.geometry.width
        r0, r1 = sc.reach
        e = 1e-6  # rounding of the values typed
        if x + length / 2 < r0 - e or x - length / 2 > r1 + e or abs(y) + w > width / 2 + e:
            raise ValueError(
                f"dig_area does not hold the trench of the built-in motion of {self.spec.name} "
                f"(x {r1:g} to {r0:g} m, y {-w:.3f} to {w:.3f} m): change the area or use "
                "--policy idle")

    def _tool_T(self, q: np.ndarray) -> np.ndarray:
        k = self.ik
        return k.k.link_transform(k.pin_link, {k.j[r]: v for r, v in
                                               zip(("boom", "arm", "bucket"), q, strict=True)})

    @staticmethod
    def _pitch(T: np.ndarray) -> float:
        return float(np.arctan2(T[0, 2], T[0, 0]))

    def _pose(self, r: float, z: float, pitch: float, q0: np.ndarray, edge: bool = True
              ) -> np.ndarray:
        """Joints with the lowest point of the bucket at height `z` and its cutting edge
        (`edge`) or its pin at the radius `r`."""
        g = self.spec.tool.geometry
        c, s = np.cos(pitch), np.sin(pitch)
        p = np.asarray(g.profile_xz, float)
        pin_r = r - (c * g.edge_xz[0] + s * g.edge_xz[1] if edge else 0.0)
        pin_z = z - float((c * p[:, 1] - s * p[:, 0]).min())
        q = np.array(q0, float)
        for _ in range(4):  # the pin does not depend on the bucket joint: converges at once
            b = q[2]
            q = self.ik.solve(pin_r, pin_z, b, q)
            err = _wrap(pitch - self._pitch(self._tool_T(np.array([q[0], q[1], b]))))
            q[2] = float(np.clip(b + self._sign * err, self.ik.lo[2], self.ik.hi[2]))
        return q

    def act(self, s: SiteState) -> SiteDriveCommand:
        if self.phase == "start":
            self.check()
            self._goto("to_dig", s.t)
        ph = self.phase
        if ph not in ("to_dig", "penetrate", "dig", "curl"):
            return super().act(s)
        self._tick(s)
        if self.clear is not None:
            self._base_motion(s)
        track = self._track if self.clear is None else self._track_clear
        sc, q = self.sc, self._q_now(s)
        depth = min(sc.layer * (self.cycle + 1), sc.depth)
        r0, r1 = sc.reach
        p0, p1, p2 = sc.attitudes
        az = sc.dig_azimuths[self.cycle % len(sc.dig_azimuths)]
        if ph == "to_dig":
            late = self._late(s.t)
            if abs(_wrap(az - s.joints["swing"])) > 0.05 and not late:
                return track(s, self.ik.solve(*sc.lift_rz, 0.5, q), az)  # high until there
            q_t = self._pose(r0, 0.3, p0, q)
            if self._close(s, q_t, az, 0.05) or late:
                self._goto("penetrate", s.t)
            return track(s, q_t, az)
        if ph == "penetrate":
            q_t = self._pose(r0, -depth, p0, q)
            if self._close(s, q_t, az, 0.04) or self.phase_t > 4.0:
                self._goto("dig", s.t)
            return self._track_low(s, q_t, az)
        if ph == "dig":
            f = min(self.phase_t * sc.dig_speed / (r0 - r1), 1.0)
            if f >= 1.0:
                self._goto("curl", s.t)
                self._curl_r = float(self._tool_T(q)[0, 3])
            return self._track_low(s, self._pose(r0 - f * (r0 - r1), -depth, p0 + (p1 - p0) * f,
                                                 q), az, gain=4.0)
        # curl on the floor of the trench, then straight up, then to the height of the swing
        up = max(self.phase_t - 2.0, 0.0) * sc.lift_speed
        if up < depth + 0.9:
            pitch = p1 + (p2 - p1) * min(self.phase_t / 2.0, 1.0)
            q_t = self._pose(self._curl_r, up - depth + 0.03, pitch, q, edge=False)
        else:
            q_t = self.ik.solve(*sc.lift_rz, sc.bucket_angles[2], q)
            if (self._close(s, q_t, az, 0.06) or self.phase_t > 15.0) and self.dump_ready:
                self._goto("swing_dump", s.t)
        return self._track_low(s, q_t, az, gain=4.0)


# ---------------------------------------------------------------------------- dozer
@dataclass
class DozerScenario:
    passes: tuple[tuple[float, float], ...] = ((0.0, 13.0), (0.0, 14.5))  # x start, x end
    lane_y: float = 0.0
    blade_down: float = 0.05  # rad lift joint (positive lowers): edge slightly below grade
    blade_up: float = -0.30
    push_speed: float = 1.1
    return_speed: float = -1.4
    # stall rule of the physical dozer (off for the kinematic machine, which
    # cannot stall): while pushing, a forward speed below stall_speed for stall_time s raises
    # the blade target by retry_raise rad (at most retry_max in a pass) and the push goes on;
    # the next pass starts at blade_down again. The phase timeout stays the last safety net.
    stall_retry: bool = False
    stall_speed: float = 0.1
    stall_time: float = 1.5
    retry_raise: float = 0.05
    retry_max: float = 0.2


class DozerPushPolicy(_Phased):
    """Push passes along a lane: lower blade, push to x_end, raise blade, reverse to start."""

    def __init__(self, spec: SiteMachineSpec, sc: DozerScenario | None = None) -> None:
        self.spec, self.sc = spec, sc or DozerScenario()
        super().__init__()

    def reset(self) -> None:
        super().reset()
        self.k = 0
        self.raise_offset = 0.0  # stall rule: blade raised this far above blade_down (rad)
        self.stall_retries: list[tuple[float, float]] = []  # (time, raise_offset after it)
        self._slow_t = 0.0

    def _heading(self, s: SiteState, target_yaw: float, direction: float = 1.0) -> float:
        # keep the lane: heading + lateral error correction (pure pursuit-like). The lateral
        # velocity is v*sin(yaw), so when reversing (direction -1) the yaw that steers back to
        # the lane has the opposite sign.
        e_y = s.y - self.sc.lane_y
        return float(np.clip(2.0 * _wrap(target_yaw - s.yaw) - 0.4 * e_y * direction
                             * np.sign(np.cos(s.yaw)), -0.3, 0.3))

    def _stall_rule(self, s: SiteState, dt: float) -> float:
        """Blade target of the push with the stall rule (physical dozer only)."""
        sc = self.sc
        if s.v < sc.stall_speed and self.phase_t > 2.0:
            self._slow_t += dt
        else:
            self._slow_t = 0.0
        if self._slow_t >= sc.stall_time:
            self._slow_t = 0.0
            if self.raise_offset < sc.retry_max - 1e-9:
                self.raise_offset = min(self.raise_offset + sc.retry_raise, sc.retry_max)
                self.stall_retries.append((round(s.t, 2), round(self.raise_offset, 3)))
        return sc.blade_down - self.raise_offset

    def act(self, s: SiteState) -> SiteDriveCommand:
        dt = self._tick(s)
        sc = self.sc
        lift = s.joints["lift"]
        ph = self.phase
        x0, x1 = sc.passes[min(self.k, len(sc.passes) - 1)]
        if ph == "start":
            self._goto("lower", s.t)
            ph = self.phase
        if ph == "lower":
            self.raise_offset = 0.0
            rate = 2.0 * (sc.blade_down - lift)
            if abs(sc.blade_down - lift) < 0.01 or self._late(s.t):
                self._goto("push", s.t)
            v = 0.5 if s.x < x0 else 0.0
            return SiteDriveCommand(v=v, yaw_rate=self._heading(s, 0.0),
                                    joint_rates={"lift": rate})
        if ph == "push":
            down = self._stall_rule(s, dt) if sc.stall_retry else sc.blade_down
            if s.x >= x1 or self._late(s.t):
                self._goto("raise", s.t)
            return SiteDriveCommand(v=sc.push_speed, yaw_rate=self._heading(s, 0.0),
                                    joint_rates={"lift": 2.0 * (down - lift)})
        if ph == "raise":
            if abs(sc.blade_up - lift) < 0.02 or self._late(s.t):
                self._goto("reverse", s.t)
            return SiteDriveCommand(v=0.0, joint_rates={"lift": 2.0 * (sc.blade_up - lift)})
        if ph == "reverse":
            if s.x <= x0 - 1.0 or self._late(s.t):
                self.k += 1
                self._goto("lower" if self.k < len(sc.passes) else "done", s.t)
            return SiteDriveCommand(v=sc.return_speed,
                                    yaw_rate=self._heading(s, 0.0, float(np.sign(sc.return_speed))),
                                    joint_rates={"lift": 2.0 * (sc.blade_up - lift)})
        return SiteDriveCommand(joint_rates={"lift": 2.0 * (sc.blade_up - lift)})


@dataclass
class DozerCutScenario:
    """Thin cuts into flat ground along x; the ground starts at height 0."""
    area: tuple[float, float, float, float, float]  # `dig_area`
    layer: float = 0.1  # m, how much deeper each pass cuts
    passes: int = 2
    lane_y: float = 0.0
    slope: float = 0.25  # of the ends of the cut
    speed: float = 0.8  # m/s
    return_speed: float = -1.4
    clear: float = 2.0  # m beyond the area where the soil is left
    gain: float = 3.0  # rad/s of the lift joint per m of the edge
    # forward speed below which the blade counts as stuck, for how long, and how far it goes up then
    stall_speed: float = 0.15  # m/s
    stall_time: float = 1.0  # s
    stall_raise: float = 0.02  # m


class DozerCutPolicy(_Phased):
    """Cuts the flat ground of a `dig_area` in thin layers, pushes the soil out of it and backs up.
    The height of the edge follows a line: down into the ground at one end of the area, up again at
    the other. It comes from the pose of the machine (with its pitch) and the lift joint, not from
    the soil. When the machine gets stuck, the line of this pass goes up a little."""

    def __init__(self, spec: SiteMachineSpec, sc: DozerCutScenario) -> None:
        self.spec, self.sc = spec, sc
        self._kin = spec.kinematics()
        self._lift = spec.joints["lift"]
        self._up = self._kin.limits(self._lift)[0] + 0.01  # lifting is the negative direction
        x, _, length, _, depth = sc.area
        self.x0, self.x1 = x - length / 2, x + length / 2
        self.deepest = min(sc.layer * sc.passes, depth)
        self.phase_timeout = max(60.0, 2.0 * (self.x1 + sc.clear) / sc.speed)  # s, a long area
        super().__init__()

    def reset(self) -> None:
        super().reset()
        self.k = 0
        self.raised = 0.0  # m, of the line of this pass
        self.stall_retries: list[tuple[float, float]] = []  # (time, `raised` after it)
        self._slow_t = 0.0

    def check(self) -> None:
        """ValueError if the cut does not fit into the ground that can be dug."""
        _, y, length, width, _ = self.sc.area
        w = 0.5 * self.spec.tool.geometry.width
        need = 2.0 * self.deepest / self.sc.slope + 2.0
        if length < need - 1e-6 or self.sc.lane_y - w < y - width / 2 - 1e-6 \
                or self.sc.lane_y + w > y + width / 2 + 1e-6 or self.x0 < self.edge(0.0, 0.0, 0.0, 0.0)[0]:
            raise ValueError(
                f"dig_area does not hold the cut of the built-in motion of {self.spec.name} (at least "
                f"{need:.1f} m long, y {self.sc.lane_y - w:.2f} to {self.sc.lane_y + w:.2f} m, in front "
                "of the blade): change the area or use --policy idle")

    def edge(self, x: float, z: float, pitch: float, lift: float) -> tuple[float, float]:
        """x and z of the cutting edge (heading along x)."""
        T = self._kin.link_transform(self.spec.tool.link, {self._lift: lift})
        ex, ez = self.spec.tool.geometry.edge_xz
        px, _, pz = T[:3, :3] @ np.array([ex, 0.0, ez]) + T[:3, 3]
        c, s = np.cos(pitch), np.sin(pitch)
        return float(x + c * px - s * pz), float(z + s * px + c * pz)

    def line(self, x: float) -> float:
        """Height of the edge of this pass at x."""
        depth = min(self.sc.layer * (self.k + 1), self.deepest)
        inside = min(x - self.x0, self.x1 - x) * self.sc.slope
        return self.raised - min(max(inside, 0.0), depth)

    def act(self, s: SiteState) -> SiteDriveCommand:
        dt = self._tick(s)
        sc, lift = self.sc, s.joints["lift"]
        if self.phase == "start":
            self.check()
            self._goto("cut", s.t)
        ex, ez = self.edge(s.x, s.z, s.pitch, lift)
        if self.phase == "cut":
            self._slow_t = self._slow_t + dt if s.v < sc.stall_speed and self.phase_t > 3.0 else 0.0
            if self._slow_t > sc.stall_time:
                self._slow_t = 0.0
                self.raised += sc.stall_raise
                self.stall_retries.append((round(s.t, 2), round(self.raised, 3)))
            if ex > self.x1 + sc.clear or self._late(s.t):
                self._goto("raise", s.t)
            before = 0.1 if ex < self.x0 - 0.3 else 0.0  # above the ground on the way there
            rate = float(np.clip(sc.gain * (ez - self.line(ex) - before), -0.25, 0.25))
            return SiteDriveCommand(v=sc.speed, yaw_rate=self._heading(s, 1.0),
                                    joint_rates={"lift": rate})
        up = 2.0 * (self._up - lift)
        if self.phase == "raise":
            if abs(self._up - lift) < 0.02 or self._late(s.t):
                self._goto("reverse", s.t)
        elif self.phase == "reverse":
            if ex <= self.x0 - 1.0 or self._late(s.t):
                self.k += 1
                self.raised = self._slow_t = 0.0
                self._goto("cut" if self.k < sc.passes else "done", s.t)
            return SiteDriveCommand(v=sc.return_speed, yaw_rate=self._heading(s, -1.0),
                                    joint_rates={"lift": up})
        return SiteDriveCommand(joint_rates={"lift": up})

    def _heading(self, s: SiteState, direction: float) -> float:
        # nothing for a small error: a bulldozer that pushes hard does not follow small turns
        w = -2.0 * _wrap(s.yaw) - 0.4 * (s.y - self.sc.lane_y) * direction
        return float(np.clip(w, -0.3, 0.3)) if abs(w) > 0.06 else 0.0


# ---------------------------------------------------------------------------- dump truck
@dataclass
class DumpTruckScenario:
    load_x: float  # base x at which the vessel centre is under the conveyor stream
    dump_x: float  # base x at which to tip
    lane_y: float = 0.0
    load_time: float = 16.0  # s of conveyor running (flow x time = planned load)
    creep: float = 0.6  # m back-and-forth while loading to spread the load
    speed: float = 1.2
    tip: float = -1.05  # rad vessel joint (negative tips up)


class DumpTruckLoadPolicy(_Phased):
    """Drive under the conveyor, load while creeping, drive to the dump spot, tip, lower."""

    def __init__(self, spec: SiteMachineSpec, sc: DumpTruckScenario) -> None:
        super().__init__()
        self.spec, self.sc = spec, sc

    def _goto_x(self, s: SiteState, x_t: float, vmax: float) -> tuple[float, bool]:
        e = x_t - s.x
        v = float(np.clip(0.8 * e, -vmax, vmax))
        return v, abs(e) < 0.05 and abs(s.v) < 0.05

    def act(self, s: SiteState) -> SiteDriveCommand:
        self._tick(s)
        sc = self.sc
        ves = s.joints["vessel"]
        yaw_cmd = float(np.clip(-1.0 * _wrap(s.yaw) - 0.3 * (s.y - sc.lane_y), -0.2, 0.2))
        ph = self.phase
        if ph == "start":
            self._goto("approach", s.t)
            ph = self.phase
        if ph == "approach":
            v, ok = self._goto_x(s, sc.load_x, sc.speed)
            if ok or self._late(s.t):
                self._goto("load", s.t)
            return SiteDriveCommand(v=v, yaw_rate=yaw_cmd)
        if ph == "load":
            x_t = sc.load_x + sc.creep * np.sin(2 * np.pi * self.phase_t / 8.0)
            v, _ = self._goto_x(s, x_t, 0.4)
            if self.phase_t >= sc.load_time:
                self._goto("settle", s.t)
            return SiteDriveCommand(v=v, yaw_rate=yaw_cmd, conveyor_on=True)
        if ph == "settle":  # wait for the stream in flight to land
            if self.phase_t > 1.5:
                self._goto("haul", s.t)
            v, _ = self._goto_x(s, sc.load_x, 0.4)
            return SiteDriveCommand(v=v, yaw_rate=yaw_cmd)
        if ph == "haul":
            v, ok = self._goto_x(s, sc.dump_x, sc.speed)
            if ok or self._late(s.t):
                self._goto("tip", s.t)
            return SiteDriveCommand(v=v, yaw_rate=yaw_cmd)
        if ph == "tip":
            if self.phase_t > 9.0:
                self._goto("lower", s.t)
            return SiteDriveCommand(joint_rates={"vessel": 2.0 * (sc.tip - ves)})
        if ph == "lower":
            if abs(ves) < 0.01 or self._late(s.t):
                self._goto("drive_off", s.t)
            return SiteDriveCommand(joint_rates={"vessel": 2.0 * (0.0 - ves)})
        if ph == "drive_off":
            v, ok = self._goto_x(s, sc.dump_x + 4.0, sc.speed)
            if ok or self._late(s.t):
                self._goto("done", s.t)
            return SiteDriveCommand(v=v, yaw_rate=yaw_cmd)
        return SiteDriveCommand()


# Contract 0.4.0 renames (S2): the old names still import, with a DeprecationWarning.
__getattr__ = module_aliases(globals(), {"CarrierScenario": "DumpTruckScenario",
                                         "CarrierLoadPolicy": "DumpTruckLoadPolicy"})
