"""
garage_env.py -- DE PYBULLET-WERELD
===================================
Bouwt de garage (muren, pilaren, doel), laadt de auto en de voetganger, en
simuleert alles in 3D. PyBullet is de 'echte wereld':
  - apply(u, ped_pos): krijgt de input (a, delta) van de planner en rijdt DT verder
  - get_state():       geeft de gemeten toestand (x, y, theta, v) van de auto terug
  - hit_...():         controleert botsingen
Getallen (afmetingen, posities) staan in config.py, niet hier.
"""
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

import numpy as np
import pybullet
from pybullet_utils.bullet_client import BulletClient
import pybullet_data
import config as C
from dynamics import limit_controls


class GarageEnv:
    def __init__(self, gui=False, ped_pos=C.PED_START):
        """gui=True: opent een 3D-venster. gui=False: rekent zonder venster (sneller)."""
        self.gui = gui
        self.physics = BulletClient(pybullet.GUI if gui else pybullet.DIRECT)
        self.reset(ped_pos)

    def reset(self, ped_pos=C.PED_START):
        p = self.physics
        p.resetSimulation()
        p.setAdditionalSearchPath(pybullet_data.getDataPath())   # map met standaardmodellen (vloer, racecar)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(C.DT / C.SIM_SUBSTEPS)
        self.floor = p.loadURDF("plane.urdf")                                  # de vloer
        self.static_ids = []          # alle muren en pilaren (voor botsingscontrole)
        self._build_garage()
        self._load_car()
        self.ped = None
        self.ped_pos = ped_pos
        if ped_pos is not None:
            self._load_pedestrian()
        self._hit_static = False
        self.min_clearance = self.clearance()
        self._hit_ped = self.min_clearance is not None and self.min_clearance <= 0.
        self.v_cmd = 0.0              # gewenste snelheid van de auto [m/s]
        if self.gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)       # zijpanelen van PyBullet verbergen
            # camera: (afstand, draaihoek, kijkhoek, punt waar je naar kijkt)
            p.resetDebugVisualizerCamera(0.9 * C.GARAGE_SIZE, 0, -75,
                                         [C.GARAGE_SIZE / 2, C.GARAGE_SIZE / 2, 0])

    # ------------------------------------------------------------------ bouwen
    def _box(self, x0, x1, y0, y1):
        """Maak een vast grijs blok van x0..x1, y0..y1 [m] (een muur)."""
        p = self.physics
        half = [(x1 - x0) / 2, (y1 - y0) / 2, C.WALL_H / 2]                 # halve afmetingen
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half)          # vorm voor botsingen
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half,             # vorm voor de weergave
                                  rgbaColor=[0.6, 0.6, 0.6, 1])
        # massa 0 = staat vast, valt niet om en beweegt niet
        self.static_ids.append(p.createMultiBody(0, col, vis, [(x0 + x1) / 2, (y0 + y1) / 2, C.WALL_H / 2]))

    def _build_garage(self):
        p = self.physics
        G, t = C.GARAGE_SIZE, C.WALL_T
        # buitenmuren: onder, boven, links, rechts
        for box in [(-t, G + t, -t, 0), (-t, G + t, G, G + t), (-t, 0, 0, G), (G, G + t, 0, G)]:
            self._box(*box)
        # binnenmuren uit config.WALLS (lijnstuk -> dun blok)
        for box in C.WALL_BOXES:
            self._box(*box)
        # pilaren (paarse cilinders)
        for (x, y) in C.PILLARS:
            col = p.createCollisionShape(p.GEOM_CYLINDER, radius=C.PILLAR_RADIUS, height=C.WALL_H)
            vis = p.createVisualShape(p.GEOM_CYLINDER, radius=C.PILLAR_RADIUS, length=C.WALL_H,
                                      rgbaColor=[0.3, 0.2, 0.4, 1])
            self.static_ids.append(p.createMultiBody(0, col, vis, [x, y, C.WALL_H / 2]))
        # doelgebied: groene schijf, alleen zichtbaar (geen botsing)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=C.GOAL_TOL, length=0.01, rgbaColor=[0, 0.8, 0, 0.5])
        p.createMultiBody(0, -1, vis, [*C.GOAL, 0.005])

    def _load_car(self):
        """Laad de racecar op START en zoek de wiel- en stuurgewrichten op."""
        p = self.physics
        x, y, th = C.START
        # The bundled chassis mesh is visual-only. Add a solid box to a temporary
        # copy so the gap between the wheels also participates in contacts.
        folder = Path(pybullet_data.getDataPath()) / "racecar"
        model = ET.parse(folder / "racecar.urdf")
        for mesh in model.iter("mesh"):
            mesh.set("filename", str(folder / mesh.get("filename")))
        chassis = model.find("link[@name='chassis']")
        chassis.append(ET.fromstring(
            '<collision><origin xyz="0.178 0 0"/>'
            '<geometry><box size="0.456 0.29 0.06"/></geometry></collision>'
        ))
        with NamedTemporaryFile(suffix=".urdf") as temporary:
            model.write(temporary)
            temporary.flush()
            self.car = p.loadURDF(temporary.name, [x, y, 0.001],
                                  p.getQuaternionFromEuler([0, 0, th]))
        self.wheels, self.steering = [], []
        for j in range(p.getNumJoints(self.car)):
            name = p.getJointInfo(self.car, j)[1].decode()
            if "steering_hinge" in name:
                self.steering.append(j)        # 2 stuurgewrichten (voorwielen)
            elif "wheel_joint" in name:
                self.wheels.append(j)          # 4 wielen
        for j in self.wheels:                  # standaardmotoren uit, wij sturen ze zelf aan
            p.setJointMotorControl2(self.car, j, p.VELOCITY_CONTROL, targetVelocity=0, force=0)

        if len(self.steering) != 2 or len(self.wheels) != 4:
            raise RuntimeError("Unexpected racecar joint layout")
        for _ in range(60):
            p.stepSimulation()  # settle tyre contacts before t=0

    def _load_pedestrian(self):
        """Voetganger = rode cilinder zonder massa; wij zetten hem elke stap zelf neer."""
        p = self.physics
        col = p.createCollisionShape(p.GEOM_CYLINDER, radius=C.PED_RADIUS, height=0.6)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=C.PED_RADIUS, length=0.6, rgbaColor=[1, 0, 0, 1])
        self.ped = p.createMultiBody(0, col, vis, [*self.ped_pos, 0.3])

    # ------------------------------------------------------------------ simuleren
    def apply(self, u, ped_pos):
        """Voer input u = (a, delta) uit gedurende DT en zet de voetganger op ped_pos.

        a     [m/s^2]: versnelling -> wordt opgeteld bij de gewenste snelheid v_cmd
        delta [rad]  : stuurhoek   -> stuurgewrichten draaien naar deze hoek
        """
        p = self.physics
        a, delta = limit_controls(u)
        # Ackermann angles about the front pivots. Each tyre follows a different
        # radius. Joint order in racecar.urdf is left/right, rear before front.
        curvature = np.tan(delta) / C.L
        side = np.array([1., -1.])
        longitudinal = 1 - side * C.HALF_TRACK * curvature
        lateral = C.L * curvature
        angles = np.arctan2(lateral, longitudinal)
        offset = side * C.WHEEL_OFFSET * curvature
        ratios = np.r_[longitudinal - offset, np.hypot(longitudinal, lateral) - offset]
        p.setJointMotorControlArray(self.car, self.steering, p.POSITION_CONTROL,
                                    targetPositions=angles, forces=[10.] * 2,
                                    positionGains=[0.35] * 2)
        start_speed = self.v_cmd
        self.v_cmd = float(np.clip(start_speed + a * C.DT, 0., C.V_MAX))
        if self.ped is not None:
            displacement = np.asarray(ped_pos) - self.ped_pos
        for i in range(1, C.SIM_SUBSTEPS + 1):
            fraction = i / C.SIM_SUBSTEPS
            speed = start_speed + fraction * (self.v_cmd - start_speed)
            p.setJointMotorControlArray(self.car, self.wheels, p.VELOCITY_CONTROL,
                                        targetVelocities=ratios * (speed / C.ROLLING_RADIUS),
                                        forces=[10.] * 4)
            if self.ped is not None:
                pos = self.ped_pos + fraction * displacement
                p.resetBasePositionAndOrientation(self.ped, [*pos, 0.3], [0, 0, 0, 1])
            p.stepSimulation()
            # Latch even a brief contact between two planner observations.
            for point in p.getContactPoints(bodyA=self.car):
                if point[8] <= 0:
                    self._hit_ped |= point[2] == self.ped
                    self._hit_static |= point[2] in self.static_ids
            if self.ped is not None:
                gap = self.clearance()
                self.min_clearance = min(self.min_clearance, gap)
                self._hit_ped |= gap <= 0
        self.ped_pos = ped_pos

    def clearance(self):
        """Signed minimum distance [m] between the Bullet links and cylinder."""
        if self.ped is None:
            return None
        points = self.physics.getClosestPoints(self.car, self.ped, 2 * C.GARAGE_SIZE)
        return min(point[8] for point in points)

    def get_state(self):
        """Gemeten toestand van de auto: (x [m], y [m], theta [rad], v [m/s]).
        Het referentiepunt van de racecar is het midden van de achteras."""
        p = self.physics
        pos, orn = p.getBasePositionAndOrientation(self.car)
        th = p.getEulerFromQuaternion(orn)[2]                  # alleen de draaiing om de z-as
        lin, _ = p.getBaseVelocity(self.car)
        v = lin[0] * np.cos(th) + lin[1] * np.sin(th)          # snelheid in rijrichting
        return np.array([pos[0], pos[1], th, v])

    # ------------------------------------------------------------------ botsingen
    def hit_pedestrian(self):
        """True als de auto de voetganger raakt."""
        return self._hit_ped

    def hit_static(self):
        """True als de auto een muur of pilaar raakt."""
        return self._hit_static

    def close(self):
        self.physics.disconnect()
