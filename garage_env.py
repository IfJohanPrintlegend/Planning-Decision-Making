"""
garage_env.py -- DE PYBULLET-WERELD
===================================
Bouwt de garage (muren, pilaren, doel), laadt de auto en de voetganger, en
simuleert alles in 3D. PyBullet is de 'echte wereld':
  - apply(u, ped_pos): krijgt de input (a, delta) van de planner en rijdt DT verder
  - get_state():       geeft de gemeten toestand (x, y, theta, v) van de auto terug
  - hit_...():         controleert botsingen
  - clearance_...():   vrije afstand tussen de rechthoekige auto en voetganger / muren
Getallen (afmetingen, posities) staan in config.py, niet hier.
"""
import numpy as np
import pybullet as p
import pybullet_data
import config as C


def rect_disc_clearance(state, centre, radius):
    """Vrije afstand [m] tussen de rechthoekige auto en een schijf; <= 0 is een botsing."""
    dx, dy = centre[0] - state[0], centre[1] - state[1]
    c, s = np.cos(state[2]), np.sin(state[2])
    bx, by = c * dx + s * dy, -s * dx + c * dy             # middelpunt in het autoframe
    ox = max(C.CAR_REAR - bx, bx - C.CAR_FRONT)            # < 0 = tussen achter- en voorkant
    oy = abs(by) - C.CAR_HALF_WIDTH
    outside = np.hypot(max(ox, 0.0), max(oy, 0.0))
    return float(outside + min(max(ox, oy), 0.0) - radius)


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
    def __init__(self, gui=False, with_pedestrian=True):
        """gui=True: opent een 3D-venster. gui=False: rekent zonder venster (sneller).
        with_pedestrian=False: scenario S0, er staat geen voetganger in de garage."""
        p.connect(p.GUI if gui else p.DIRECT)
        self.gui = gui
        p.setAdditionalSearchPath(pybullet_data.getDataPath())   # map met standaardmodellen (vloer, racecar)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(C.DT / C.SIM_SUBSTEPS)
        p.loadURDF("plane.urdf")                                  # de vloer
        self.static_ids = []          # alle muren en pilaren (voor botsingscontrole)
        self._build_garage()
        self._load_car()
        self._load_footprint()
        self.ped = None
        if with_pedestrian:
            self._load_pedestrian()
        self.ped_pos = C.PED_START.copy()
        self.min_ped_clearance = np.inf     # kleinste vrije afstand in de laatste apply()
        self.min_static_clearance = np.inf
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

    def _load_footprint(self):
        """Onzichtbare rechthoek die met de auto meebeweegt. Hij botst zelf nergens mee, maar
        we meten er de afstand tot muren en pilaren mee. Nodig omdat de carrosserie in de URDF
        geen botsingsvorm heeft: alleen de wielen, de lidar en de camera hebben die."""
        half = [(C.CAR_FRONT - C.CAR_REAR) / 2, C.CAR_HALF_WIDTH, 0.05]
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=half)
        # zonder eigen weergave tekent PyBullet de botsingsvorm; daarom een onzichtbaar klein punt
        dot = p.createVisualShape(p.GEOM_SPHERE, radius=0.001, rgbaColor=[0, 0, 0, 0])
        self.footprint = p.createMultiBody(0, shape, dot, [0, 0, -5])
        p.setCollisionFilterGroupMask(self.footprint, -1, 0, 0)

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
        v_from = self.v_cmd
        self.v_cmd = float(np.clip(v_from + np.clip(a, C.A_MIN, C.A_MAX) * C.DT, 0.0, C.V_MAX))
        cmd = wheel_commands(1.0, float(np.clip(delta, -C.DELTA_MAX, C.DELTA_MAX)))
        for j in self.steering:
            p.setJointMotorControl2(self.car, j, p.POSITION_CONTROL,
                                    targetPosition=cmd[self.joint_side[j][0]]["steer"])
        ped_from, ped_to = self.ped_pos, np.asarray(ped_pos, float)
        self.min_ped_clearance = self.min_static_clearance = np.inf
        for i in range(C.SIM_SUBSTEPS):
            if self.ped is not None:   # voetganger beweegt vloeiend mee, niet in sprongen van DT
                q = ped_from + (ped_to - ped_from) * (i + 1) / C.SIM_SUBSTEPS
                p.resetBasePositionAndOrientation(self.ped, [q[0], q[1], 0.3], [0, 0, 0, 1])
            # snelheid loopt binnen DT lineair op of af: een echte versnelling, geen sprong
            v = v_from + (self.v_cmd - v_from) * (i + 1) / C.SIM_SUBSTEPS
            for j in self.wheels:      # snelheid [m/s] -> wieltoerental [rad/s]
                side, axle = self.joint_side[j]
                p.setJointMotorControl2(self.car, j, p.VELOCITY_CONTROL,
                                        targetVelocity=v * cmd[side][axle] / C.WHEEL_RADIUS, force=10)
            p.stepSimulation()
            state = self.get_state()   # elke substap meten, zodat we geen kort contact missen
            if self.ped is not None:
                self.min_ped_clearance = min(self.min_ped_clearance,
                                             rect_disc_clearance(state, q, C.PED_RADIUS))
            self.min_static_clearance = min(self.min_static_clearance, self.clearance_static(state))
        self.ped_pos = ped_to

    def get_state(self):
        """Gemeten toestand van de auto: (x [m], y [m], theta [rad], v [m/s]).
        Het referentiepunt van de racecar is het midden van de achteras."""
        pos, orn = p.getBasePositionAndOrientation(self.car)
        th = p.getEulerFromQuaternion(orn)[2]                  # alleen de draaiing om de z-as
        lin, _ = p.getBaseVelocity(self.car)
        v = lin[0] * np.cos(th) + lin[1] * np.sin(th)          # snelheid in rijrichting
        return np.array([pos[0], pos[1], th, v])

    # ------------------------------------------------------------------ botsingen
    def clearance_static(self, state, max_dist=0.5):
        """Vrije afstand [m] van de auto-rechthoek tot de dichtstbijzijnde muur of pilaar
        (max_dist als er binnen die afstand niets staat)."""
        mid = (C.CAR_FRONT + C.CAR_REAR) / 2
        pos = [state[0] + mid * np.cos(state[2]), state[1] + mid * np.sin(state[2]), 0.08]
        p.resetBasePositionAndOrientation(self.footprint, pos, p.getQuaternionFromEuler([0, 0, state[2]]))
        best = max_dist
        for body in self.static_ids:
            for contact in p.getClosestPoints(self.footprint, body, max_dist):
                best = min(best, contact[8])
        return best

    def hit_pedestrian(self):
        """True als de auto-rechthoek tijdens de laatste apply() de voetganger raakte."""
        return self.min_ped_clearance <= 0.0

    def hit_static(self):
        """True als de auto-rechthoek tijdens de laatste apply() een muur of pilaar raakte."""
        return self.min_static_clearance <= 0.0

    # ------------------------------------------------------------------ weergave
    def draw_plan(self, planned_xy=None, ped_prediction=None):
        """Teken (alleen met venster) het gekozen plan (blauw) en de voorspelling (oranje)."""
        if not self.gui:
            return
        self._lines = getattr(self, "_lines", {})
        for name, pts, colour in (("plan", planned_xy, [0, 0.3, 1]), ("ped", ped_prediction, [1, 0.5, 0])):
            if pts is None or len(pts) < 2:
                continue
            old = self._lines.get(name, [-1] * (len(pts) - 1))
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
