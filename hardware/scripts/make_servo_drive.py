#!/usr/bin/env python3
"""Generate the servo-drive auger for the pond feeder.

Input : hardware/printables/Auger.stl (unchanged original)
Output: Auger_servo.stl

The FS90R horn plugs directly into the auger: a 5.5 mm boss is added to the flat
face of the disc, with the cat-feeder style crossed horn slots (7.5 mm wide,
5 mm deep, open at both ends) and a centre pocket for the horn screw head.
No separate coupler. Frame: +Z runs toward the flights, disc face is Z=0, the
boss extends toward -Z (print the auger standing on the boss face).
"""
import sys, numpy as np, trimesh

src, out = sys.argv[1], sys.argv[2]
E = 'manifold'

def cyl(r, z0, z1, sections=96):
    m = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections)
    m.apply_translation([0, 0, (z0 + z1) / 2])
    return m

def box(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1-x0, y1-y0, z1-z0])
    m.apply_translation([(x0+x1)/2, (y0+y1)/2, (z0+z1)/2])
    return m

U = lambda *a: trimesh.boolean.union(list(a), engine=E)
D = lambda a, *b: trimesh.boolean.difference([a, *b], engine=E)

BOSS_R, BOSS_H = 11.5, 5.5      # disc radius is 12.6
SLOT_W, SLOT_D = 7.5, 5.0       # cat feeder horn slot
RELIEF_R, RELIEF_D = 5.5, 6.0   # horn screw head pocket (0.5 mm into the disc)

auger = trimesh.load(f'{src}/Auger.stl')
boss = cyl(BOSS_R, -BOSS_H, 0.3)
slots = [box(-21, 21, -SLOT_W/2, SLOT_W/2, -BOSS_H - 1, -BOSS_H + SLOT_D),
         box(-SLOT_W/2, SLOT_W/2, -21, 21, -BOSS_H - 1, -BOSS_H + SLOT_D)]
relief = cyl(RELIEF_R, -BOSS_H - 1, -BOSS_H + RELIEF_D, 48)
auger_servo = D(U(auger, boss), *slots, relief)
auger_servo.export(f'{out}/Auger_servo.stl')
m = auger_servo
print('Auger_servo watertight', m.is_watertight, 'vol %.0f' % m.volume, 'bounds', m.bounds.round(2).tolist())
