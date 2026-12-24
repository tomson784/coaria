"""Contact sheet of the assets/models machines (coaria.robots.cad_models) in a few poses.

  .venv/bin/python scripts/preview_cad_models.py [--out outputs/experiments/cad_models]

Loads the normalised URDF of each model in Genesis (kinematic, no physics), sets the joints
(display linkages solved), renders side and three-quarter views and writes one image.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

POSES = {
    "cad_wl": [{}, {"boom_joint": 0.8, "bucket_joint": 0.5, "articulation_joint": 0.4},
               {"boom_joint": 1.45, "bucket_joint": -1.7}],
    "cad_backhoe": [{}, {"boom_joint": 0.5, "arm_joint": -0.9, "bucket_joint": -1.2},
                    {"swing_joint": 0.8, "boom_joint": -0.5, "arm_joint": 0.3,
                     "bucket_joint": 0.6}],
    # zero pose; boom up, arm in, bucket curled to its limit; swung, boom down, arm out, bucket
    # open to its limit (four-bar and cylinders at both ends of the bucket range)
    "cad_backhoe20": [{}, {"boom_joint": 0.5, "arm_joint": -0.8, "bucket_joint": 1.57},
                      {"swing_joint": 0.8, "boom_joint": -0.6, "arm_joint": 0.9,
                       "bucket_joint": -1.04}],
    "cad_dozer": [{}, {"blade_lift_joint": 0.3}, {"blade_lift_joint": -0.12,
                                                  "blade_tilt_joint": 0.15}],
    "cad_truck": [{}, {"bed_joint": 0.45, "steer_left_joint": 0.4, "steer_right_joint": 0.4},
                  {"bed_joint": 0.85}],
    "cad_conveyor": [{}],
}

SCALE = {"cad_backhoe20": 2.0}  # view distance / centre relative to its kind (20 t class)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="outputs/experiments/cad_models")
    ap.add_argument("--models", default=",".join(POSES))
    ap.add_argument("--res", default="640x420")
    args = ap.parse_args()
    import genesis as gs
    import imageio.v3 as iio

    from coaria.robots.cad_models import (
        LinkageSolver,
        cad_model,
        display_q,
        urdf_text,
        write_urdf,
    )
    from coaria.robots.kinematics import URDFKinematics
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    W, H = (int(v) for v in args.res.split("x"))
    gs.init(backend=gs.cpu, logging_level="warning")
    names = args.models.split(",")
    scene = gs.Scene(show_viewer=False, renderer=gs.renderers.Rasterizer(),
                     vis_options=gs.options.VisOptions(ambient_light=(0.35, 0.35, 0.35)))
    scene.add_entity(gs.morphs.Plane())
    ents, models = {}, {}
    for k, n in enumerate(names):
        m = cad_model(n)
        models[n] = m
        ents[n] = scene.add_entity(gs.morphs.URDF(file=str(write_urdf(m, out / "urdf")),
                                                  fixed=True, pos=(0, 60.0 * k, 0),
                                                  collision=False),
                                   material=gs.materials.Kinematic())
    cam = scene.add_camera(res=(W, H), pos=(0, -15, 4), lookat=(0, 0, 1), fov=40, far=200.0)
    scene.build()
    rows = []
    for k, n in enumerate(names):
        m, ent = models[n], ents[n]
        text = urdf_text(m)
        kin = URDFKinematics(text)
        solver = LinkageSolver(m, kin) if m.linkages else None
        dof_names = [j.name for j in ent.joints if j.n_dofs]
        dof_idx = [j.dofs_idx_local[0] for j in ent.joints if j.n_dofs]
        size = {"wheel_loader": 1.0, "excavator": 0.75, "dozer": 0.75, "dump_truck": 1.0,
                "plant": 1.3}[m.kind] * SCALE.get(n, 1.0)
        row = []
        for pose in POSES.get(n, [{}]):
            q = display_q(m, kin, text, pose, solver)
            ent.set_dofs_position(np.array([q.get(d, 0.0) for d in dof_names]), dof_idx)
            if m.kind == "wheel_loader":
                ent.set_pos((0, 60.0 * k, 0.8))
            c = np.array([2.0 if m.kind in ("wheel_loader", "excavator") else 1.0, 60.0 * k,
                          1.5]) * np.array([SCALE.get(n, 1.0), 1.0, SCALE.get(n, 1.0)])
            for off in ((0.0, -13.0, 2.5), (9.0, -9.0, 6.0)):
                cam.set_pose(pos=c + size * np.array(off), lookat=c, up=(0, 0, 1))
                row.append(np.asarray(cam.render(force_render=True)[0]))
        rows.append(np.concatenate(row, axis=1))
    wmax = max(r.shape[1] for r in rows)
    sheet = np.concatenate([np.pad(r, ((0, 0), (0, wmax - r.shape[1]), (0, 0)),
                                   constant_values=255) for r in rows], axis=0)
    iio.imwrite(out / "preview.jpg", sheet, quality=85)
    print(out / "preview.jpg", sheet.shape)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
