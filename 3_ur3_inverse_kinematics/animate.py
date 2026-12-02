"""Animate FK (home → goal) and IK (DLS iterations start → solution) as GIFs."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from check import Q_GOAL, Q_START
from fk import forward
from ik import solve
from render import JOINTS, quat_from_matrix, set_pose

ROOT = Path(__file__).resolve().parent


def make_camera():
    import mujoco

    cam = mujoco.MjvCamera()
    cam.lookat[:] = [-0.05, -0.05, 0.35]
    cam.distance = 1.7
    cam.azimuth = 140
    cam.elevation = -22
    return cam


def render_frame(renderer, model, data, cam):
    renderer.update_scene(data, camera=cam)
    return renderer.render().copy()


def save_gif(path: Path, frames: list, fps: int = 20):
    import imageio.v2 as imageio

    path.parent.mkdir(exist_ok=True)
    imageio.mimsave(path, frames, fps=fps, loop=0)
    print(path, len(frames), "frames")


def interpolate_qs(q0, q1, n=48):
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    # shortest joint path on circle for each hinge
    d = q1 - q0
    d = (d + np.pi) % (2 * np.pi) - np.pi
    alphas = np.linspace(0, 1, n)
    return [q0 + a * d for a in alphas]


def main():
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "scene.xml"))
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=480, width=640)
    cam = make_camera()
    frames_dir = ROOT / "frames"

    q_home = np.zeros(6)
    target = forward(Q_GOAL)

    # --- FK gif: home → goal joints (axes follow EE via FK) ---
    fk_frames = []
    for q in interpolate_qs(q_home, Q_GOAL, n=56):
        set_pose(model, data, q, forward(q))
        fk_frames.append(render_frame(renderer, model, data, cam))
    # hold final pose
    fk_frames.extend([fk_frames[-1]] * 12)
    save_gif(frames_dir / "fk.gif", fk_frames, fps=18)

    # --- IK gif: DLS path from start; axes stay on TARGET pose ---
    q_ik, err, hist = solve(Q_START, target, return_history=True)
    print("IK final pos err", float(np.linalg.norm(err[:3])), "n_iters", len(hist))

    # densify history a bit for smoother gif
    ik_path = []
    for a, b in zip(hist[:-1], hist[1:]):
        ik_path.extend(interpolate_qs(a, b, n=4)[:-1])
    ik_path.append(hist[-1])
    # hold start briefly
    ik_frames = []
    set_pose(model, data, Q_START, target)
    for _ in range(8):
        ik_frames.append(render_frame(renderer, model, data, cam))
    for q in ik_path:
        set_pose(model, data, q, target)
        ik_frames.append(render_frame(renderer, model, data, cam))
    ik_frames.extend([ik_frames[-1]] * 14)
    save_gif(frames_dir / "ik.gif", ik_frames, fps=18)

    # also write stills if missing
    from render import save

    set_pose(model, data, Q_START, forward(Q_START))
    save(renderer, model, data, frames_dir / "ik_start.png")
    set_pose(model, data, Q_GOAL, target)
    save(renderer, model, data, frames_dir / "fk.png")
    set_pose(model, data, q_ik, target)
    save(renderer, model, data, frames_dir / "ik.png")


if __name__ == "__main__":
    main()
