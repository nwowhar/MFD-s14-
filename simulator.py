"""
simulator.py — Fake ECU data for Phase 0 bench testing
Swap this out for can_decoder.py when hardware arrives
"""

import math
import random


class Simulator:
    def __init__(self):
        self.t = self.rpm = self.tps = 0.0
        self.boost    = -0.85
        self.coolant  = 82.0
        self.oil_p    = 380.0
        self.oil_t    = 88.0
        self.iat      = 38.0
        self.lambda_  = 1.0
        self.speed    = 0.0
        self.voltage  = 14.1
        self.knock    = 0.0
        self.fuel_p   = 320.0
        self.ethanol  = 0.0
        self.odo      = 135352.0
        self.gear     = 1
        self._phase   = 'idle'
        self._phase_t = 0.0

    def update(self, dt):
        self.t        += dt
        self._phase_t += dt
        dur = {'idle': 3.0, 'spool': 0.8, 'pull': 5.0, 'lift': 1.5}
        if self._phase_t > dur[self._phase]:
            self._phase_t = 0.0
            seq = ['idle', 'spool', 'pull', 'lift']
            self._phase = seq[(seq.index(self._phase) + 1) % 4]

        tr, tt, tb = 850.0, 2.0, -0.9
        if self._phase == 'idle':
            tr = 850 + math.sin(self.t * 0.3) * 30
            self.speed = max(0, self.speed - 20 * dt)
            self.gear  = 1
        elif self._phase == 'spool':
            tr, tt, tb = 3800, 65.0, 0.15
            self.speed = min(60, self.speed + 30 * dt)
        elif self._phase == 'pull':
            f  = min(1.0, self._phase_t / 5.0)
            tr = 3500 + f * 4200
            tt, tb = 96.0, 0.9 + math.sin(self._phase_t * 2) * 0.07
            self.speed = min(220, self.speed + 38 * dt)
            self.gear  = (1 if self.speed < 55 else 2 if self.speed < 95
                          else 3 if self.speed < 135 else 4 if self.speed < 170 else 5)
        elif self._phase == 'lift':
            tr, tt, tb = 2000, 3.0, -0.72
            self.speed = max(0, self.speed - 28 * dt)

        s = lambda c, t, r: c + (t - c) * min(1.0, r * dt)
        self.rpm     = s(self.rpm,   tr, 3.5)
        self.tps     = s(self.tps,   tt, 4.0)
        self.boost   = s(self.boost, tb, 2.8)
        self.coolant = s(self.coolant, 90.0, 0.02) + random.uniform(-0.1, 0.1)
        self.oil_t   = s(self.oil_t,   92.0, 0.01) + random.uniform(-0.1, 0.1)
        self.iat     = 36 + self.boost * 14 + random.uniform(-0.4, 0.4)
        self.oil_p   = 200 + (self.rpm / 8500) * 420 + random.uniform(-10, 10)
        self.fuel_p  = 280 + (self.rpm / 8500) * 120 + random.uniform(-5,  5)
        self.lambda_ = (1.0 if self._phase in ('idle', 'lift')
                        else 0.83 + random.uniform(-0.02, 0.02))
        self.voltage = 14.1 + random.uniform(-0.05, 0.05)
        self.knock   = max(0, self.knock - dt * 2.5)
        if self.rpm > 7000 and random.random() < 0.004:
            self.knock = random.uniform(0.25, 0.75)
        self.odo    += self.speed / 3600 * dt

    def data(self):
        return {
            'rpm':     self.rpm,
            'tps':     self.tps,
            'boost':   self.boost,
            'coolant': self.coolant,
            'oil_p':   self.oil_p,
            'oil_t':   self.oil_t,
            'iat':     self.iat,
            'lambda':  self.lambda_,
            'afr':     self.lambda_ * 14.7,
            'gear':    self.gear,
            'speed':   self.speed,
            'voltage': self.voltage,
            'knock':   self.knock,
            'fuel_p':  self.fuel_p,
            'ethanol': self.ethanol,
            'odo':     self.odo,
        }
