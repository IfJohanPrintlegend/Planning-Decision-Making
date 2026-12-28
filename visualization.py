"""Optional garage markings and planner previews. No collision shapes."""
from pathlib import Path

import numpy as np

import config as C


def _paint(physics, starts, ends, width, colour, height):
    """Draw all the strokes in one flat visual mesh, including in DIRECT."""
    dx, dy = (ends - starts).T
    offsets = np.column_stack((-dy, dx)) * (width / (2 * np.hypot(dx, dy)))[:, None]
    corners = np.stack((starts - offsets, ends - offsets,
                        ends + offsets, starts + offsets), axis=1).reshape(-1, 2)
    vertices = np.column_stack((corners, np.full(len(corners), height)))
    faces = np.arange(len(starts))[:, None] * 4 + [0, 1, 2, 0, 2, 3]
    visual = physics.createVisualShape(physics.GEOM_MESH, vertices=vertices.tolist(),
                                       normals=[[0, 0, 1]] * len(vertices),
                                       indices=faces.ravel().tolist(), rgbaColor=colour)
    physics.createMultiBody(baseMass=0, baseCollisionShapeIndex=-1, baseVisualShapeIndex=visual)


class Overlay:
    """Construct once per world, after reset. Debug lines are GUI-only."""

    def __init__(self, env):
        self.env = env
        self.preview_id = -1
        # Uniformly spaced dashes, stopping at the goal disc.
        xy = C.REF_WAYPOINTS
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        s = np.arange(0, arc[-1] - C.GOAL_TOL - 0.14, 0.23)
        starts = np.column_stack([np.interp(s, arc, axis) for axis in xy.T])
        ends = np.column_stack([np.interp(s + 0.14, arc, axis) for axis in xy.T])
        navy = [0.12, 0.24, 0.36, 1]
        _paint(env.physics, starts, ends, 0.036, navy, 0.004)

        # Floor lettering behind the car and on the green goal disc.
        a = C.START[:2] + np.array([[-0.09, -0.42], [0, -0.19], [0.09, -0.42],
                                     [-0.06, -0.34], [0.06, -0.34]])
        _paint(env.physics, a[[0, 1, 3]], a[[1, 2, 4]], 0.035, navy, 0.004)
        b = C.GOAL + np.array([[-0.08, 0], [-0.08, 0.14], [0.04, 0.14], [0.09, 0.10],
                               [0.09, 0.04], [0.04, 0], [0.09, -0.04], [0.09, -0.10],
                               [0.04, -0.14], [-0.08, -0.14], [-0.08, 0], [0.04, 0]])
        _paint(env.physics, b[:-1], b[1:], 0.04, [1, 1, 1, 1], 0.014)

    def update(self, state, trajectory, prediction):
        """Preview the selected car plan in blue and pedestrian forecast in orange."""
        if not self.env.gui:
            return
        p = self.env.physics
        # A debug API call can block for a display refresh. Submit both paths
        # as one set of closely spaced coloured points and reuse its ID.
        points, colours = [], []
        for origin, future, colour in ((state, trajectory, [0.02, 0.45, 0.95]),
                                       (self.env.ped_pos, prediction, [1, 0.35, 0])):
            if future is None:
                continue
            xy = np.vstack([origin[:2], future[:, :2]])
            dense = np.linspace(xy[:-1], xy[1:], 8, endpoint=False).reshape(-1, 2)
            points.extend(np.column_stack((dense, np.full(len(dense), 0.035))).tolist())
            colours.extend([colour] * len(dense))
        self.preview_id = p.addUserDebugPoints(points, colours, pointSize=3,
                                               replaceItemUniqueId=self.preview_id)


def screenshot(env, path):
    """Save a fixed-camera TinyRenderer frame with the same view as the demo."""
    from PIL import Image

    p = env.physics
    width, height = 1080, 900
    centre = C.GARAGE_SIZE / 2
    view = p.computeViewMatrixFromYawPitchRoll([centre, centre, 0], 0.9 * C.GARAGE_SIZE,
                                                0, -75, 0, 2)
    projection = p.computeProjectionMatrixFOV(66, width / height, 0.05, 40)
    rgba = p.getCameraImage(width, height, view, projection, renderer=p.ER_TINY_RENDERER)[2]
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.asarray(rgba, dtype=np.uint8).reshape(height, width, 4)).save(path)
