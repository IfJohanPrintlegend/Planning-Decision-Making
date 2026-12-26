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
import numpy as np
import pybullet as p
import pybullet_data
import config as C


class GarageEnv:
    def __init__(self, gui=False):
        """gui=True: opent een 3D-venster. gui=False: rekent zonder venster (sneller)."""
        p.connect(p.GUI if gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())   # map met standaardmodellen (vloer, racecar)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(C.DT / C.SIM_SUBSTEPS)
        p.loadURDF("plane.urdf")                                  # de vloer
        self.static_ids = []          # alle muren en pilaren (voor botsingscontrole)
        self._build_garage()
        self._load_car()
        self._load_pedestrian()
        self.v_cmd = 0.0              # gewenste snelheid van de auto [m/s]
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)       # zijpanelen van PyBullet verbergen
            # camera: (afstand, draaihoek, kijkhoek, punt waar je naar kijkt)
            p.resetDebugVisualizerCamera(0.9 * C.GARAGE_SIZE, 0, -75,
                                         [C.GARAGE_SIZE / 2, C.GARAGE_SIZE / 2, 0])

    # ------------------------------------------------------------------ bouwen
    def _box(self, x0, x1, y0, y1):
        """Maak een vast grijs blok van x0..x1, y0..y1 [m] (een muur)."""
        half = [(x1 - x0) / 2, (y1 - y0) / 2, C.WALL_H / 2]                 # halve afmetingen
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half)          # vorm voor botsingen
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half,             # vorm voor de weergave
                                  rgbaColor=[0.6, 0.6, 0.6, 1])
        # massa 0 = staat vast, valt niet om en beweegt niet
        self.static_ids.append(p.createMultiBody(0, col, vis, [(x0 + x1) / 2, (y0 + y1) / 2, C.WALL_H / 2]))

    def _build_garage(self):
        G, t = C.GARAGE_SIZE, C.WALL_T
        # buitenmuren: onder, boven, links, rechts
        for box in [(-t, G + t, -t, 0), (-t, G + t, G, G + t), (-t, 0, 0, G), (G, G + t, 0, G)]:
            self._box(*box)
        # binnenmuren uit config.WALLS (lijnstuk -> dun blok)
        for (x0, y0, x1, y1) in C.WALLS:
            h = C.WALL_T / 2
            self._box(min(x0, x1) - h, max(x0, x1) + h, min(y0, y1) - h, max(y0, y1) + h)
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
        x, y, th = C.START
        self.car = p.loadURDF("racecar/racecar.urdf", [x, y, 0.05], p.getQuaternionFromEuler([0, 0, th]))
        self.wheels, self.steering = [], []
        for j in range(p.getNumJoints(self.car)):
            name = p.getJointInfo(self.car, j)[1].decode()
            if "steering_hinge" in name:
                self.steering.append(j)        # 2 stuurgewrichten (voorwielen)
            elif "wheel_joint" in name:
                self.wheels.append(j)          # 4 wielen
        for j in self.wheels:                  # standaardmotoren uit, wij sturen ze zelf aan
            p.setJointMotorControl2(self.car, j, p.VELOCITY_CONTROL, targetVelocity=0, force=0)

    def _load_pedestrian(self):
        """Voetganger = rode cilinder zonder massa; wij zetten hem elke stap zelf neer."""
        col = p.createCollisionShape(p.GEOM_CYLINDER, radius=C.PED_RADIUS, height=0.6)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=C.PED_RADIUS, length=0.6, rgbaColor=[1, 0, 0, 1])
        self.ped = p.createMultiBody(0, col, vis, [*C.PED_START, 0.3])

    # ------------------------------------------------------------------ simuleren
    def apply(self, u, ped_pos):
        """Voer input u = (a, delta) uit gedurende DT en zet de voetganger op ped_pos.

        a     [m/s^2]: versnelling -> wordt opgeteld bij de gewenste snelheid v_cmd
        delta [rad]  : stuurhoek   -> stuurgewrichten draaien naar deze hoek
        """
        a, delta = u
        self.v_cmd = float(np.clip(self.v_cmd + a * C.DT, 0.0, C.V_MAX))
        for j in self.wheels:          # snelheid [m/s] -> wieltoerental [rad/s]
            p.setJointMotorControl2(self.car, j, p.VELOCITY_CONTROL,
                                    targetVelocity=self.v_cmd / C.WHEEL_RADIUS, force=10)
        for j in self.steering:
            p.setJointMotorControl2(self.car, j, p.POSITION_CONTROL, targetPosition=float(delta))
        p.resetBasePositionAndOrientation(self.ped, [ped_pos[0], ped_pos[1], 0.3], [0, 0, 0, 1])
        for _ in range(C.SIM_SUBSTEPS):
            p.stepSimulation()

    def get_state(self):
        """Gemeten toestand van de auto: (x [m], y [m], theta [rad], v [m/s]).
        Het referentiepunt van de racecar is het midden van de achteras."""
        pos, orn = p.getBasePositionAndOrientation(self.car)
        th = p.getEulerFromQuaternion(orn)[2]                  # alleen de draaiing om de z-as
        lin, _ = p.getBaseVelocity(self.car)
        v = lin[0] * np.cos(th) + lin[1] * np.sin(th)          # snelheid in rijrichting
        return np.array([pos[0], pos[1], th, v])

    # ------------------------------------------------------------------ botsingen
    def hit_pedestrian(self):
        """True als de auto de voetganger raakt."""
        return bool(p.getContactPoints(self.car, self.ped))

    def hit_static(self):
        """True als de auto een muur of pilaar raakt."""
        return any(p.getContactPoints(self.car, b) for b in self.static_ids)

    def close(self):
        p.disconnect()
