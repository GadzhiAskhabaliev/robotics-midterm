"""Animate UR3 moving from home pose to the FK goal joints → frames/fk.gif."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from fk import forward

ROOT = Path(__file__).resolve().parent
Q_GOAL = np.array([0.4, -1.0, 1.1, -1.3, 1.2, 0.5])
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


def quat_from_matrix(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2.0
        q = np.array(
            [
                0.25 * s,
                (R[2, 1] - R[1, 2]) / s,
                (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s,
            ]
        )
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2.0
        q = np.zeros(4)
        q[0] = (R[k, j] - R[j, k]) / s
        q[i + 1] = 0.25 * s
        q[j + 1] = (R[i, j] + R[j, i]) / s
        q[k + 1] = (R[i, k] + R[k, i]) / s
    return q / np.linalg.norm(q)


def set_pose(model, data, q, frame):
    import mujoco

    for name, value in zip(JOINTS, q):
        data.qpos[model.joint(name).qposadr] = value
    data.mocap_pos[0] = frame[:3, 3]
    data.mocap_quat[0] = quat_from_matrix(frame[:3, :3])
    mujoco.mj_forward(model, data)


def interpolate_qs(q0, q1, n=56):
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    d = (q1 - q0 + np.pi) % (2 * np.pi) - np.pi
    return [q0 + a * d for a in np.linspace(0, 1, n)]


def main():
    import imageio.v2 as imageio
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(ROOT / "model" / "scene.xml"))
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=480, width=640)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [-0.05, -0.05, 0.35]
    cam.distance = 1.7
    cam.azimuth = 140
    cam.elevation = -22

    frames = []
    for q in interpolate_qs(np.zeros(6), Q_GOAL, n=56):
        set_pose(model, data, q, forward(q))
        renderer.update_scene(data, camera=cam)
        frames.append(renderer.render().copy())
    frames.extend([frames[-1]] * 12)

    out = ROOT / "frames" / "fk.gif"
    out.parent.mkdir(exist_ok=True)
    imageio.mimsave(out, frames, fps=18, loop=0)
    print(out, len(frames), "frames")

    # still
    from PIL import Image

    Image.fromarray(frames[-1]).save(ROOT / "frames" / "fk.png")
    print(ROOT / "frames" / "fk.png")


if __name__ == "__main__":
    main()
