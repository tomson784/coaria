"""Implement sequences (coaria.control.front_sequence) on a first-order joint test model."""
import itertools
import math

import pytest

from coaria.control.front_sequence import (
    EXCAVATOR_JOINTS,
    POSITION,
    VELOCITY,
    WHEEL_LOADER_JOINTS,
    ExcavatorCycle,
    FrontSequenceParams,
    FrontSequencer,
    JointModel,
    JointSpec,
    SequenceStep,
    make_sequencer,
    steps_from_obj,
)

DT = 0.1  # 10 Hz commands (external sample rate)
# the external topic bridge start pose of cad_backhoe (external convention)
EXC_HOME = {"swing_joint": 0.0, "boom_joint": -0.4, "arm_joint": 1.6, "bucket_joint": 1.2}
WL_HOME = {"lift_joint": 0.0, "tilt_joint": 0.0}


def run(seq: FrontSequencer, model: JointModel, t_max: float, sub: int = 5):
    t, cmds, trace = 0.0, [], []
    while t < t_max:
        c = seq.update(t, model.q)
        cmds.append(c)
        if c.done or c.failed:
            break
        for _ in range(sub):
            model.step(c, DT / sub)
        trace.append(dict(model.q))
        t += DT
    return cmds, trace, t


@pytest.mark.parametrize("mode", [POSITION, VELOCITY])
def test_excavator_cycle_completes_in_order(mode):
    seq = make_sequencer("excavator", mode=mode)
    m = JointModel(EXCAVATOR_JOINTS, EXC_HOME)
    cmds, trace, _t = run(seq, m, 200)
    assert cmds[-1].done, seq.phase
    phases = [p for _, p in seq.log]
    assert phases == [s.name for s in ExcavatorCycle().steps()] + ["done"]
    assert all(c.mode == mode for c in cmds)
    assert cmds[0].names == tuple(EXCAVATOR_JOINTS)
    # the final pose is the last step targets (swing back to the pile) within the tolerance
    assert abs(m.q["swing_joint"] - ExcavatorCycle().pile_swing) <= 0.1
    # the dump step reached the dump swing angle
    assert max(q["swing_joint"] for q in trace) >= ExcavatorCycle().dump_swing - 0.1
    for q in trace:  # joint ranges kept
        for j, spec in EXCAVATOR_JOINTS.items():
            if not spec.continuous:
                assert spec.lower - 1e-9 <= q[j] <= spec.upper + 1e-9


def test_position_commands_are_smooth_and_rate_limited():
    seq = make_sequencer("excavator", mode=POSITION)
    m = JointModel(EXCAVATOR_JOINTS, EXC_HOME)
    cmds, _, _ = run(seq, m, 200)
    for a, b in itertools.pairwise(cmds):
        for j, (va, vb) in zip(a.names, zip(a.values, b.values)):
            spec = EXCAVATOR_JOINTS[j]
            d = vb - va
            if spec.continuous:
                d = math.remainder(d, 2 * math.pi)
            # smoothstep peak rate = rate_scale * max_rate (+ small slack for the start jump
            # when a step begins from the measured angle)
            assert abs(d) / DT <= spec.max_rate + 0.05, (j, a.phase, b.phase, d)


def test_velocity_mode_rates_are_limited_and_zero_when_done():
    seq = make_sequencer("excavator", mode=VELOCITY)
    m = JointModel(EXCAVATOR_JOINTS, EXC_HOME)
    cmds, _, t = run(seq, m, 200)
    for c in cmds:
        for j, v in c.as_dict().items():
            assert abs(v) <= EXCAVATOR_JOINTS[j].max_rate + 1e-9
    after = seq.update(t + DT, m.q)
    assert after.done and after.values == (0.0,) * 4


def test_done_position_mode_holds_final_targets():
    seq = make_sequencer("wheel_loader", mode=POSITION)
    m = JointModel(WHEEL_LOADER_JOINTS, WL_HOME)
    cmds, _, t = run(seq, m, 120)
    assert cmds[-1].done
    hold = seq.update(t + 1.0, m.q).as_dict()
    assert hold == pytest.approx({"lift_joint": 0.0, "tilt_joint": 0.0})


@pytest.mark.parametrize("mode", [POSITION, VELOCITY])
def test_wheel_loader_cycle(mode):
    seq = make_sequencer("wheel_loader", mode=mode)
    m = JointModel(WHEEL_LOADER_JOINTS, WL_HOME)
    cmds, trace, _ = run(seq, m, 120)
    assert cmds[-1].done
    assert [p for _, p in seq.log] == ["carry", "rack_back", "raise", "dump", "level", "lower",
                                      "done"]
    assert max(q["lift_joint"] for q in trace) >= 1.0 - 0.1
    assert min(q["tilt_joint"] for q in trace) <= -0.6 + 0.1


def test_swing_takes_the_short_way_across_pi():
    joints = {"swing_joint": JointSpec(0.5, continuous=True)}
    seq = FrontSequencer(joints, [SequenceStep("s", {"swing_joint": -3.0})])
    m = JointModel(joints, {"swing_joint": 3.0})
    cmds, trace, _ = run(seq, m, 30)
    assert cmds[-1].done
    # short way: 3.0 -> pi -> -3.0 (0.28 rad), never through 0
    assert all(abs(q["swing_joint"]) > 2.9 for q in trace)
    assert all(-math.pi < c.values[0] <= math.pi for c in cmds)


def test_targets_are_clamped_to_joint_range():
    seq = make_sequencer("excavator", steps=[SequenceStep("x", {"boom_joint": 5.0})])
    m = JointModel(EXCAVATOR_JOINTS, EXC_HOME)
    cmds, _, _ = run(seq, m, 60)
    assert cmds[-1].done
    assert m.q["boom_joint"] == pytest.approx(EXCAVATOR_JOINTS["boom_joint"].upper, abs=0.1)


def test_timeout_fails_and_holds():
    joints = {"boom_joint": JointSpec(0.35, -1.0, 1.0)}
    seq = FrontSequencer(joints, [SequenceStep("lower", {"boom_joint": 0.8}, timeout=1.0)],
                         FrontSequenceParams(mode=VELOCITY))
    # the joint never moves (e.g. blocked)
    t, c = 0.0, None
    while t < 20:
        c = seq.update(t, {"boom_joint": 0.0})
        if c.failed:
            break
        t += DT
    assert c.failed and c.phase == "failed:lower" and c.values == (0.0,)
    seq_p = FrontSequencer(joints, [SequenceStep("lower", {"boom_joint": 0.8}, timeout=1.0)])
    t = 0.0
    while t < 20:
        c = seq_p.update(t, {"boom_joint": 0.0})
        if c.failed:
            break
        t += DT
    assert c.failed and c.values == pytest.approx((0.8,))  # holds the last reference


def test_dwell_and_loops():
    joints = {"lift_joint": JointSpec(0.5, -1, 1)}
    steps = [SequenceStep("up", {"lift_joint": 0.5}, dwell=1.0),
             SequenceStep("down", {"lift_joint": 0.0})]
    seq = FrontSequencer(joints, steps, loops=2)
    m = JointModel(joints, {"lift_joint": 0.0})
    cmds, _, _ = run(seq, m, 60)
    assert cmds[-1].done
    assert [p for _, p in seq.log] == ["up", "down", "up", "down", "done"]
    (t_up, _), (t_down, _) = seq.log[0], seq.log[1]
    assert t_down - t_up >= 1.0 + 1.5 * 0.5 / (0.8 * 0.5) - 1e-9


def test_validation_and_steps_from_obj():
    with pytest.raises(ValueError):
        FrontSequenceParams(mode="effort")
    with pytest.raises(ValueError):
        make_sequencer("dozer")
    with pytest.raises(ValueError):
        FrontSequencer(EXCAVATOR_JOINTS, [SequenceStep("x", {"lift_joint": 0.1})])
    with pytest.raises(KeyError):
        make_sequencer("excavator").update(0.0, {"boom_joint": 0.0})
    steps = steps_from_obj({"steps": [{"name": "a", "targets": {"boom_joint": 0.1},
                                        "dwell": 0.5},
                                       {"targets": {"arm_joint": 1.0}, "tolerance": 0.05}]})
    assert steps[0] == SequenceStep("a", {"boom_joint": 0.1}, None, 0.5, None)
    assert steps[1].name == "step1" and steps[1].tolerance == 0.05
    with pytest.raises(ValueError):
        steps_from_obj([])


EXAMPLES = __import__("pathlib").Path(__file__).resolve().parents[1] / "examples" / "ros2_ext_topics"


@pytest.mark.parametrize("name,home", [("excavator_cycle.yaml", EXC_HOME),
                                       ("wheel_loader_cycle.yaml", WL_HOME)])
@pytest.mark.parametrize("mode", [POSITION, VELOCITY])
def test_example_cycles_run_on_the_test_model(name, home, mode):
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((EXAMPLES / name).read_text())
    seq = make_sequencer(cfg["kind"], mode=mode, steps=steps_from_obj(cfg))
    m = JointModel(seq.joints, home)
    cmds, _, _ = run(seq, m, 200)
    assert cmds[-1].done
    assert [p for _, p in seq.log][:-1] == [s["name"] for s in cfg["steps"]]
    for st in steps_from_obj(cfg):  # example targets lie inside the joint ranges
        for j, v in st.targets.items():
            spec = seq.joints[j]
            assert spec.continuous or spec.lower <= v <= spec.upper, (name, st.name, j)


def test_default_excavator_cycle_matches_example_file():
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((EXAMPLES / "excavator_cycle.yaml").read_text())
    ex = steps_from_obj(cfg)
    default = ExcavatorCycle().steps()
    assert [s.name for s in ex] == [s.name for s in default]
    for a, b in zip(ex, default):
        assert a.targets == pytest.approx(dict(b.targets), abs=1e-4)


def test_make_sequencer_does_not_mutate_params():
    p = FrontSequenceParams(mode=POSITION, tolerance=0.05)
    seq = make_sequencer("excavator", mode=VELOCITY, params=p)
    assert p.mode == POSITION and seq.p.mode == VELOCITY and seq.p.tolerance == 0.05
    with pytest.raises(ValueError):
        make_sequencer("excavator", mode="effort", params=p)


def test_excavator_swing_is_limited_like_the_bridge():
    """The COARIA bridge's swing stops at +-pi (not continuous): the sample does not take a
    short way across +-pi it could not follow, and the ranges stay inside the reference excavator's."""
    spec = EXCAVATOR_JOINTS["swing_joint"]
    assert not spec.continuous and (spec.lower, spec.upper) == (-math.pi, math.pi)
    seq = FrontSequencer(EXCAVATOR_JOINTS, [SequenceStep("s", {"swing_joint": -3.0})])
    m = JointModel(EXCAVATOR_JOINTS, {**EXC_HOME, "swing_joint": 3.0})
    cmds, trace, _ = run(seq, m, 60)
    assert cmds[-1].done
    assert min(q["swing_joint"] for q in trace) < 0.0 < max(q["swing_joint"] for q in trace)
    ref_ranges = {"boom_joint": (-1.137, 1.0), "arm_joint": (0.594, 2.687),
             "bucket_joint": (-0.622, 2.372)}
    for j, (lo, hi) in ref_ranges.items():
        assert lo <= EXCAVATOR_JOINTS[j].lower < EXCAVATOR_JOINTS[j].upper <= hi, j
