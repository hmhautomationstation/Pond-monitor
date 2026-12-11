#!/usr/bin/env python3
"""Generate the servo-drive parts for the pond feeder auger.

Inputs : hardware/printables/Auger.stl, tampa_da_tampa.stl (unchanged originals)
Outputs: Auger_servo.stl, Servo_coupler.stl, tampa_da_tampa_servo.stl

Drive interface copies the cat-feeder project so parts are interchangeable:
  hex stub 10 mm across flats on the auger, coupler hex bore 10.4 mm AF,
  horn cross-slot 7.5 mm wide x 5 mm deep, horn-screw relief r=5.5.
Auger frame: +Z runs toward the flights, the disc's flat face is Z=0, the
hex stub extends toward -Z (print the auger standing on the stub, with brim).
"""
import sys, numpy as np, trimesh
from shapely.geometry import Polygon

src, out = sys.argv[1], sys.argv[2]
E = 'manifold'

def hex_prism(af, z0, z1):
    r = af / np.sqrt(3)                       # corner radius
    pts = [(r*np.cos(np.radians(60*i)), r*np.sin(np.radians(60*i))) for i in range(6)]
    m = trimesh.creation.extrude_polygon(Polygon(pts), z1 - z0)
    m.apply_translation([0, 0, z0])
    return m

def revolve(profile, sections=96):
    m = trimesh.creation.revolve(np.array(profile, float), sections=sections)
    if m.volume < 0:                       # profile wound the other way
        m.invert()
    return m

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
I = lambda *a: trimesh.boolean.intersection(list(a), engine=E)

HEX_AF, HEX_LEN = 10.0, 10.5        # stub on auger (cat feeder: 10 AF); long enough to clear the 3.1 mm support cone
CONE_R = 9.0                        # 45 deg support cone under the disc (printability)
TIP_CH = 0.7

# ---- 1. Auger with hex drive stub --------------------------------------
auger = trimesh.load(f'{src}/Auger.stl')
corner = HEX_AF / np.sqrt(3)
hexs = hex_prism(HEX_AF, -HEX_LEN, 0.3)
# chamfer the tip: intersect with a revolved profile that bevels the end
bevel = revolve([[0, -HEX_LEN], [corner - 0.0 - TIP_CH + 0.0, -HEX_LEN],
                 [corner + 0.05, -HEX_LEN + TIP_CH], [corner + 0.05, 0.3], [0, 0.3]])
hexs = I(hexs, bevel)
cone_h = CONE_R - (corner + 0.1)
cone = revolve([[0, 0.3], [CONE_R, 0.3], [CONE_R, 0], [corner + 0.1, -cone_h], [0, -cone_h]])
auger_servo = U(auger, hexs, cone)
auger_servo.export(f'{out}/Auger_servo.stl')

# ---- 2. Servo coupler (cat-feeder style, no magnets) --------------------
# local frame: Z=0 is the servo-horn face (print that face down)
OD, H = 30.0, 12.0
body = cyl(OD / 2, 0, H)
hex_bore = hex_prism(10.4, -1, H + 1)
slots = [box(-21, 21, -3.75, 3.75, -1, 5), box(-3.75, 3.75, -21, 21, -1, 5)]
relief = cyl(5.5, -1, 6.5, 48)
coupler = D(body, hex_bore, relief, *slots)
coupler.export(f'{out}/Servo_coupler.stl')

# ---- 3. Rear cover plate with a hole for the stub/cone -------------------
cover = trimesh.load(f'{src}/tampa_da_tampa.stl')
hole = cyl(9.8, -6, 3, 96)
cover_servo = D(cover, hole)
cover_servo.export(f'{out}/tampa_da_tampa_servo.stl')

for n, m in [('Auger_servo', auger_servo), ('Servo_coupler', coupler), ('tampa_da_tampa_servo', cover_servo)]:
    print(n, 'watertight', m.is_watertight, 'vol %.0f' % m.volume, 'bounds', m.bounds.round(2).tolist())
