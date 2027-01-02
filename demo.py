"""
demo.py -- EEN SEED AFSPELEN OF OPNEMEN
=======================================
    python demo.py --scenario S3 --seed 0                       # live in het PyBullet-venster
    python demo.py --scenario S3 --seed 0 --planner dwa_cv --video   # opnemen zonder venster

--video schrijft results/demo/<naam>.gif, en .mp4 als ffmpeg is geïnstalleerd.
Oranje = voorspelling van de voetgangers, blauw = plan van de auto.
"""
import argparse
import os
import shutil
import subprocess
import tempfile
import config as C
import numpy as np
import pybullet as p
from PIL import Image
from simulate import PLANNERS, run
from world import SCENARIOS, make_world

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

    def __call__(self, env, planner, x, ped_pos, predictions, k):
        plan = planner.last["plan"][2::3, :2]
        ahead = np.zeros((0, 2)) if predictions is None else np.vstack([q[2::3] for q in predictions])
        points = np.vstack([plan, ahead])
        colours = [[0.1, 0.4, 1, 1]] * len(plan) + [[1, 0.5, 0, 1]] * len(ahead)
        self._place(np.where(np.isfinite(points), points, -50.0), colours)     # afwezig: buiten beeld
        view, proj = camera_matrices()
        img = p.getCameraImage(SIZE, SIZE, view, proj, shadow=0, renderer=p.ER_TINY_RENDERER)[2]
        self.frames.append(np.reshape(img, (SIZE, SIZE, 4))[..., :3].astype(np.uint8))


def write_video(frames, name):
    os.makedirs(os.path.dirname(name), exist_ok=True)
    images = [Image.fromarray(f) for f in frames[::2]]
    images[0].save(name + ".gif", save_all=True, append_images=images[1:], duration=2 * int(1000 * C.DT), loop=0)
    if shutil.which("ffmpeg"):
        with tempfile.TemporaryFile() as raw:
            raw.write(np.stack(frames).tobytes())
            raw.seek(0)
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
                            f"{SIZE}x{SIZE}", "-r", str(int(1 / C.DT)), "-i", "-", "-pix_fmt", "yuv420p",
                            name + ".mp4"], stdin=raw, check=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Speel één seed en scenario af")
    ap.add_argument("--planner", choices=PLANNERS, default="mppi_cv")
    ap.add_argument("--scenario", choices=SCENARIOS, default="S3")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--video", action="store_true", help="opnemen zonder venster in plaats van live afspelen")
    args = ap.parse_args()
    recorder = Recorder() if args.video else None
    m, _ = run(make_world(args.scenario, args.seed), args.planner, gui=not args.video, on_step=recorder)
    print(f"{args.scenario} seed {args.seed} {args.planner}: {m['outcome']} na {m['end_time']:.1f} s")
    if args.video:
        name = os.path.join("results", "demo", f"{args.scenario}_{args.planner}_{args.seed}")
        write_video(recorder.frames, name)
        print("->", name)
