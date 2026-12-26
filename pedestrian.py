"""
pedestrian.py -- DE VOETGANGER
==============================
STAP 4: gedrag S1-S4 (continue / stop / reverse / accelerate)
en de constant-velocity-voorspelling voor de planner toevoegen.
Nu: loopt met constante snelheid over de diagonaal en blijft aan het eind staan.
"""
import numpy as np
import config as C


class Pedestrian:
    def __init__(self, speed=C.PED_SPEED):
        self.pos = C.PED_START.copy()
        direction = (C.PED_END - C.PED_START) / np.linalg.norm(C.PED_END - C.PED_START)
        self.vel = speed * direction

    def update(self, t, dt=C.DT):
        self.pos = self.pos + self.vel * dt
        if np.dot(self.pos - C.PED_END, self.vel) > 0:     # einde bereikt
            self.pos, self.vel = C.PED_END.copy(), np.zeros(2)
