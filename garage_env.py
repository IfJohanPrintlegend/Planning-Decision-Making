"""
garage_env.py -- DE PYBULLET-WERELD
===================================
Bouwt de garage (muren, pilaren, doel), laadt de auto en de voetgangers, en
simuleert alles in 3D. PyBullet is de 'echte wereld':
  - apply(u, ...) : krijgt de input (a, delta) van de planner en rijdt DT verder
  - get_state():       geeft de gemeten toestand (x, y, theta, v) van de auto terug
  - contact:           eerste botsing van de auto (contactpunten van PyBullet), of None
  - ped_clearance:     kleinste vrije afstand tot elke voetganger over de hele run
Getallen (afmetingen, posities) staan in config.py, niet hier.
"""
import os
import tempfile
import xml.etree.ElementTree as ET
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np
import pybullet as p
import pybullet_data


PARKED = [0.0, 0.0, -5.0]      # hier staat een voetganger die er (nog) niet is


def wheel_commands(v, delta):
    """Bicycle-input -> (stuurhoeken, snelheidsfactoren) per wiel: Ackermann + differentieel.

    Alle wielen draaien om hetzelfde punt op de lijn door de achteras. Zonder dit slipt de
    auto en is zijn draaicirkel ca. 40% groter dan het bicycle model voorspelt.
    """
    kappa = np.tan(delta) / C.L                            # kromming [1/m]
    out = {}
    for side, y in (("left", C.TRACK / 2), ("right", -C.TRACK / 2)):
        rear = 1.0 - kappa * y                             # snelheid achterwiel / v
        front = np.hypot(rear, C.L * kappa)                # snelheid voorwiel / v
        out[side] = dict(steer=np.arctan2(C.L * kappa, rear), rear=v * rear, front=v * front)
    return out


class GarageEnv:
    def __init__(self, pillars=(), n_peds=0, gui=False):
        """gui=True: opent een 3D-venster. gui=False: rekent zonder venster (sneller)."""
        p.connect(p.GUI if gui else p.DIRECT)
        self.gui = gui
        p.setAdditionalSearchPath(pybullet_data.getDataPath())   # map met standaardmodellen (vloer, racecar)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(C.DT / C.SIM_SUBSTEPS)
        p.loadURDF("plane.urdf")                                  # de vloer
        self.static_ids = []          # alle muren en pilaren (voor botsingscontrole)
        self._build_garage(pillars)
        self._load_car()
        self.ped_ids = [self._load_pedestrian() for _ in range(n_peds)]
        self.contact = None           # eerste botsing: dict(kind, index, time, speed)
        self.ped_clearance = np.full(n_peds, np.inf)     # kleinste vrije afstand over de hele run [m]
        self.time = 0.0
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

    def _build_garage(self, pillars):
        G, t = C.GARAGE_SIZE, C.WALL_T
        # buitenmuren: onder, boven, links, rechts
        for box in [(-t, G + t, -t, 0), (-t, G + t, G, G + t), (-t, 0, 0, G), (G, G + t, 0, G)]:
            self._box(*box)
        # binnenmuren uit config.WALLS (lijnstuk -> dun blok)
        for (x0, y0, x1, y1) in C.WALLS:
            h = C.WALL_T / 2
            self._box(min(x0, x1) - h, max(x0, x1) + h, min(y0, y1) - h, max(y0, y1) + h)
        # pilaren (paarse cilinders)
        for (x, y) in pillars:
            col = p.createCollisionShape(p.GEOM_CYLINDER, radius=C.PILLAR_RADIUS, height=C.WALL_H)
            vis = p.createVisualShape(p.GEOM_CYLINDER, radius=C.PILLAR_RADIUS, length=C.WALL_H,
                                      rgbaColor=[0.3, 0.2, 0.4, 1])
            self.static_ids.append(p.createMultiBody(0, col, vis, [x, y, C.WALL_H / 2]))
        # doelgebied: groene schijf, alleen zichtbaar (geen botsing)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=C.GOAL_TOL, length=0.01, rgbaColor=[0, 0.8, 0, 0.5])
        p.createMultiBody(0, -1, vis, [*C.GOAL, 0.005])

    def _load_car(self):
        """Laad de racecar op START en zoek de wiel- en stuurgewrichten op.

        De carrosserie heeft in de originele URDF geen botsingsvorm (alleen wielen, lidar en camera).
        We voegen daarom in een tijdelijke kopie een blok toe met de omtrek van de auto. Zo is een
        botsing een echt PyBullet-contact. (Idee overgenomen uit de branch codex.)"""
        x, y, th = C.START
        folder = os.path.join(pybullet_data.getDataPath(), "racecar")
        model = ET.parse(os.path.join(folder, "racecar.urdf"))
        for mesh in model.iter("mesh"):
            mesh.set("filename", os.path.join(folder, mesh.get("filename")))
        size = f"{C.CAR_FRONT - C.CAR_REAR} {2 * C.CAR_HALF_WIDTH} 0.06"
        box = f'''<collision><origin xyz="{(C.CAR_FRONT + C.CAR_REAR) / 2} 0 0"/>
                  <geometry><box size="{size}"/></geometry></collision>'''
        model.find("link[@name='chassis']").append(ET.fromstring(box))
        handle, name = tempfile.mkstemp(suffix=".urdf")
        os.close(handle)
        try:
            model.write(name)
            self.car = p.loadURDF(name, [x, y, 0.05], p.getQuaternionFromEuler([0, 0, th]))
        finally:
            os.remove(name)
        self.wheels, self.steering = [], []
        self.joint_side = {}          # gewricht -> (kant, as), nodig voor de Ackermann-aansturing
        for j in range(p.getNumJoints(self.car)):
            name = p.getJointInfo(self.car, j)[1].decode()
            self.joint_side[j] = ("left" if "left" in name else "right",
                                  "front" if "front" in name else "rear")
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
        return p.createMultiBody(0, col, vis, PARKED)

    # ------------------------------------------------------------------ simuleren
    def apply(self, u, ped_from=(), ped_to=()):
        """Voer input u = (a, delta) uit gedurende DT; voetganger i loopt van ped_from[i] naar ped_to[i].
        NaN = die voetganger is er niet.

        a     [m/s^2]: versnelling -> wordt opgeteld bij de gewenste snelheid v_cmd
        delta [rad]  : stuurhoek   -> stuurgewrichten draaien naar deze hoek
        """
        a, delta = u
        v_from = self.v_cmd
        self.v_cmd = float(np.clip(v_from + np.clip(a, C.A_MIN, C.A_MAX) * C.DT, 0.0, C.V_MAX))
        cmd = wheel_commands(1.0, float(np.clip(delta, -C.DELTA_MAX, C.DELTA_MAX)))
        for j in self.steering:
            p.setJointMotorControl2(self.car, j, p.POSITION_CONTROL,
                                    targetPosition=cmd[self.joint_side[j][0]]["steer"])
        present = [i for i in range(len(self.ped_ids)) if np.isfinite([ped_from[i], ped_to[i]]).all()]
        for i, body in enumerate(self.ped_ids):
            if i not in present:
                p.resetBasePositionAndOrientation(body, PARKED, [0, 0, 0, 1])
        for step in range(1, C.SIM_SUBSTEPS + 1):
            f = step / C.SIM_SUBSTEPS
            for i in present:          # voetganger beweegt vloeiend mee, niet in sprongen van DT
                q = ped_from[i] + (ped_to[i] - ped_from[i]) * f
                p.resetBasePositionAndOrientation(self.ped_ids[i], [q[0], q[1], 0.3], [0, 0, 0, 1])
            # snelheid loopt binnen DT lineair op of af: een echte versnelling, geen sprong
            v = v_from + (self.v_cmd - v_from) * f
            for j in self.wheels:      # snelheid [m/s] -> wieltoerental [rad/s]
                side, axle = self.joint_side[j]
                p.setJointMotorControl2(self.car, j, p.VELOCITY_CONTROL,
                                        targetVelocity=v * cmd[side][axle] / C.WHEEL_RADIUS, force=10)
            speed = self.get_state()[3]          # vlak voor een eventuele botsing
            p.stepSimulation()
            self.time += C.DT / C.SIM_SUBSTEPS
            self._check_contact(present, speed)  # elke substap, zodat we geen kort contact missen

    def _check_contact(self, present, speed):
        """Onthoud de eerste botsing en werk de kleinste afstand tot de voetgangers bij."""
        hits = {point[2] for point in p.getContactPoints(bodyA=self.car) if point[8] <= 0}
        for i in present:
            near = [q[8] for q in p.getClosestPoints(self.car, self.ped_ids[i], 16.0)]
            gap = min(near) if near else np.inf
            self.ped_clearance[i] = min(self.ped_clearance[i], gap)
            if (gap <= 0 or self.ped_ids[i] in hits) and self.contact is None:
                self.contact = dict(kind="pedestrian", index=i, time=self.time, speed=speed)
        if self.contact is None and hits.intersection(self.static_ids):
            self.contact = dict(kind="static", index=-1, time=self.time, speed=speed)

    def get_state(self):
        """Gemeten toestand van de auto: (x [m], y [m], theta [rad], v [m/s]).
        Het referentiepunt van de racecar is het midden van de achteras."""
        pos, orn = p.getBasePositionAndOrientation(self.car)
        th = p.getEulerFromQuaternion(orn)[2]                  # alleen de draaiing om de z-as
        lin, _ = p.getBaseVelocity(self.car)
        v = lin[0] * np.cos(th) + lin[1] * np.sin(th)          # snelheid in rijrichting
        return np.array([pos[0], pos[1], th, v])

    # ------------------------------------------------------------------ weergave
    def draw_plan(self, planned_xy, predictions=()):
        """Teken (alleen met venster) het gekozen plan (blauw) en de voorspellingen (oranje)."""
        if not self.gui:
            return
        self._lines = getattr(self, "_lines", {})
        lines = [("plan", planned_xy, [0, 0.3, 1])]
        lines += [(i, q, [1, 0.5, 0]) for i, q in enumerate(predictions)]
        for name, pts, colour in lines:
            old = self._lines.get(name, [-1] * (len(pts) - 1))
            pts = np.where(np.isfinite(pts), pts, -5.0)        # afwezig: lijn buiten beeld
            self._lines[name] = [
                p.addUserDebugLine([*a, 0.12], [*b, 0.12], colour, 3, replaceItemUniqueId=i)
                for a, b, i in zip(pts[:-1], pts[1:], old)]

    def draw_reference(self, xy):
        """Teken (alleen met venster) het referentiepad als grijze stippellijn."""
        if self.gui:
            for a, b in zip(xy[:-1:4], xy[2::4]):
                p.addUserDebugLine([*a, 0.02], [*b, 0.02], [0.4, 0.4, 0.4], 2)

    def close(self):
        p.disconnect()
