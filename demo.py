"""
demo.py -- VIDEO VAN ÉÉN RUN ZONDER VENSTER
===========================================
Rendert de PyBullet-wereld met dezelfde kijkhoek als het 3D-venster naar figures/<naam>.gif
(en .mp4 als ffmpeg geïnstalleerd is). Oranje punten = voorspelling voetganger, blauw = plan.

    python demo.py --scenario S3 --speed 0.5 --seed 0 --planner mppi
"""
import argparse
import os
import shutil
import subprocess
import tempfile
import numpy as np
import pybullet as p
from PIL import Image
import config as C
from pedestrian import BEHAVIOURS, make_scenario
from simulate import PLANNERS, run

SIZE = 640


def camera_matrices():
    G = C.GARAGE_SIZE
    view = p.computeViewMatrixFromYawPitchRoll([G / 2, G / 2, 0], 1.3 * G, 0, -75, 0, 2)
    return view, p.computeProjectionMatrixFOV(50, 1.0, 0.1, 50)


class Recorder:
    def __init__(self):
        self.frames, self.dots = [], []

    def _place(self, points, colours):
        while len(self.dots) < len(points):                 # bolletjes zonder botsingsvorm
            vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.04, rgbaColor=colours[len(self.dots)])
            self.dots.append(p.createMultiBody(0, -1, vis, [0, 0, -5]))
        for body, q in zip(self.dots, points):
            p.resetBasePositionAndOrientation(body, [q[0], q[1], 0.65], [0, 0, 0, 1])

    def __call__(self, env, planner, x, ped_pos, prediction, t):
        plan = planner.last["plan"][2::3, :2]
        colours = [[0.1, 0.4, 1, 1]] * len(plan)
        if prediction is not None:
            plan = np.vstack([plan, prediction[2::3]])
            colours += [[1, 0.5, 0, 1]] * (len(plan) - len(colours))
        self._place(plan, colours)
        view, proj = camera_matrices()
        img = p.getCameraImage(SIZE, SIZE, view, proj, renderer=p.ER_TINY_RENDERER)[2]
        self.frames.append(np.reshape(img, (SIZE, SIZE, 4))[..., :3].astype(np.uint8))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", choices=PLANNERS, default="mppi")
    ap.add_argument("--scenario", choices=BEHAVIOURS, default="S3")
    ap.add_argument("--speed", type=float, default=C.PED_SPEED)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    rec = Recorder()
    m, _ = run(make_scenario(args.scenario, args.seed, args.speed),
               PLANNERS[args.planner](seed=50000 + args.seed), on_step=rec)
    os.makedirs("figures", exist_ok=True)
    name = f"figures/demo_{args.planner}_{args.scenario}_{args.speed}_{args.seed}"
    images = [Image.fromarray(f) for f in rec.frames[::2]]
    images[0].save(name + ".gif", save_all=True, append_images=images[1:], duration=2 * int(1000 * C.DT), loop=0)
    if shutil.which("ffmpeg"):
        with tempfile.TemporaryFile() as raw:
            raw.write(np.stack(rec.frames).tobytes())
            raw.seek(0)
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
                            f"{SIZE}x{SIZE}", "-r", str(int(1 / C.DT)), "-i", "-", "-pix_fmt", "yuv420p",
                            name + ".mp4"], stdin=raw, check=True)
    print(m["outcome"], "->", name)
