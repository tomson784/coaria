"""An excavator that fills a dump truck, and the truck that carries and tips the load: the scripted
work of `scripts/dev_golden.py` for the tests of `MachineScene`."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from dev_golden import haul_config, haul_inputs

STEPS = 520  # control steps of the whole haul


def run_haul(scene, steps=STEPS):
    """Per control step: feedback, ground truth, heights and total volume. From a reset."""
    obs, out = scene.reset(), []
    for k in range(steps):
        for n, inputs in haul_inputs(k, scene).items():
            m, st = scene.machines[n], obs[n].stamp
            m.send_command(m.schema.command(st, st.ns + 100_000_000, k, **inputs))
        obs = scene.step(5)
        out.append(({n: o.machine for n, o in obs.items()}, scene.ground_truth(),
                    scene.terrain.height.copy(), scene.total_volume()))
    return out


def check_haul(log, volume, xs):
    """Loaded, carried, tipped behind the truck, no volume lost."""
    bed = [g["truck"]["payload_volume"] for _, g, _, _ in log]
    full = bed[14 * 20 - 1]
    assert 1.0 < full < 1.3 and max(bed) < full + 1e-9 and bed[10 * 20] == 0.0
    x = [g["truck"]["pose"][0] for _, g, _, _ in log]
    assert x[-1] - x[14 * 20 - 1] > 1.0 and abs(bed[16 * 20 - 1] - full) < 1e-9  # nothing lost on the way
    assert bed[-1] < 1e-3 and abs(log[-1][0]["truck"].values[0]) < 0.05
    assert max(abs(v - volume) for *_, v in log) < 1e-9
    new = log[-1][2] - log[16 * 20 - 1][2]  # since the tipping began
    i = new.sum(axis=1).argmax()
    assert new.max() > 0.3 and -5.0 < xs[i] - x[-1] < -2.0


__all__ = ["STEPS", "check_haul", "haul_config", "run_haul"]
