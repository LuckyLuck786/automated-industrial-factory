"""Overhead power-and-free conveyor and finishing booth (feature 5).

Static structure (power track I-beam, free track with its two drop sections,
yokes, hangers to the roof purlins, drive and take-up units, lift frames with
floor guard rails, the powder-coat booth, unload stand and rack) goes to the
Factory collection; floor-standing parts are `obstacle`s. Carriers (trolleys,
load bar, spreader and hooks) and every frame that can appear (one per
carrier, one on each stand, one per rack slot) go to Machines with `dynamic`;
the C side poses carriers, toggles frame visibility and tints the frame
colour from raw steel to the coat colour.

The free track running line follows h(s) of src/overhead.c: run height, a
smoothstep ramp down to the station height, a flat bottom, a smoothstep ramp
back up, with s the plan arc length along the loop.
"""

import math

from mathutils import Matrix, Vector

from common import MeshBuilder, make_empty, make_object, rotate_mesh_x90, text_mesh
from layout import (BUILDING_HEIGHT, OH_BOOTH, OH_BOOTH_HEIGHT, OH_CARRIER_PITCH, OH_DRIVE_X, OH_EAST_X, OH_FRAME,
                    OH_FRAME_TUBE, OH_HOOK_DROP, OH_HOOK_Z, OH_LOAD_DROP, OH_NORTH_Y, OH_RACK_BAYS_Y,
                    OH_RACK_LEVELS_Z, OH_RACK_X, OH_RUN_Z, OH_SOUTH_Y, OH_SPRAY_ZONE, OH_TABLE_Z, OH_TURN_RADIUS,
                    OH_UNLOAD_DROP, OH_WEST_X)

K_CIRCLE = 0.5523          # cubic Bezier quarter circle control arm, times R
SAMPLES_PER_SEGMENT = 400  # for arc length and projection
SWEEP_STEP = 0.08          # track sweep resolution along s, m
BEAM_BOTTOM = 4.22         # power track I-beam (constant height): bottom flange
BEAM_TOP = 4.40
FREE_TRACK = (0.14, 0.08)  # free track channel width, height (centred 0.02 above the running line)
PURLIN_Z = BUILDING_HEIGHT - 0.14
HANGER_STEP = 2.5
LIFT_POST = 0.10
LIFT_TOP = 4.65
RAIL_HEIGHTS = (0.5, 1.1)
BOOTH_WALL = 0.08
BOOTH_OPEN_FRONT = 2.6     # west face is open below this height (rack access)
TRACK_OPENING_Z = 3.35     # wall openings for the carriers start here
RACK_DEPTH_X = OH_RACK_X
RACK_SLOTS = len(OH_RACK_BAYS_Y) * len(OH_RACK_LEVELS_Z)
FAN_POSITIONS = ((10.2, -6.5), (10.2, -8.5))


# --------------------------------------------------------------------------
# Path: same loop and height profile as src/overhead.c
# --------------------------------------------------------------------------

def bezier(p, t):
    u = 1.0 - t
    return p[0] * (u * u * u) + p[1] * (3 * u * u * t) + p[2] * (3 * u * t * t) + p[3] * (t * t * t)


def loop_segments():
    xw, xe, yn, ys, r = OH_WEST_X, OH_EAST_X, OH_NORTH_Y, OH_SOUTH_Y, OH_TURN_RADIUS
    N, E, S, W = Vector((0, 1, 0)), Vector((1, 0, 0)), Vector((0, -1, 0)), Vector((-1, 0, 0))
    z = OH_RUN_Z
    p = [Vector(v) for v in ((xw, ys + r, z), (xw, yn - r, z), (xw + r, yn, z), (xe - r, yn, z),
                             (xe, yn - r, z), (xe, ys + r, z), (xe - r, ys, z), (xw + r, ys, z))]

    def straight(a, b):
        return [a, a.lerp(b, 1 / 3), a.lerp(b, 2 / 3), b]

    def turn(a, da, b, db):
        arm = K_CIRCLE * r
        return [a, a + da * arm, b - db * arm, b]

    return [straight(p[0], p[1]), turn(p[1], N, p[2], E), straight(p[2], p[3]), turn(p[3], E, p[4], S),
            straight(p[4], p[5]), turn(p[5], S, p[6], W), straight(p[6], p[7]), turn(p[7], W, p[0], N)]


class Path:
    def __init__(self):
        self.segments = loop_segments()
        self.samples = []  # (s, point)
        s = 0.0
        for seg in self.segments:
            prev = seg[0]
            for i in range(SAMPLES_PER_SEGMENT + (1 if seg is self.segments[-1] else 0)):
                t = i / SAMPLES_PER_SEGMENT
                q = bezier(seg, t)
                s += (q - prev).length
                prev = q
                self.samples.append((s, q))
        self.length = s
        self.drops = [self._drop(OH_WEST_X, OH_LOAD_DROP), self._drop(OH_EAST_X, OH_UNLOAD_DROP)]

    def _drop(self, x, ys):
        return [self.project((x, y)) for y in ys]

    def project(self, xy):
        best = min(self.samples, key=lambda e: (e[1].x - xy[0]) ** 2 + (e[1].y - xy[1]) ** 2)
        return best[0]

    def point(self, s):
        s %= self.length
        lo, hi = 0, len(self.samples) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.samples[mid][0] < s:
                lo = mid
            else:
                hi = mid
        (s0, p0), (s1, p1) = self.samples[lo], self.samples[hi]
        f = (s - s0) / (s1 - s0) if s1 > s0 else 0.0
        q = p0.lerp(p1, f)
        return Vector((q.x, q.y, self.height(s)))

    def height(self, s):
        bottom = OH_HOOK_Z + OH_HOOK_DROP
        for s_in, s_a, s_b, s_out in self.drops:
            if s_in <= s < s_a:
                return OH_RUN_Z - (OH_RUN_Z - bottom) * smoothstep((s - s_in) / (s_a - s_in))
            if s_a <= s <= s_b:
                return bottom
            if s_b < s <= s_out:
                return bottom + (OH_RUN_Z - bottom) * smoothstep((s - s_b) / (s_out - s_b))
        return OH_RUN_Z

    def in_drop(self, s, margin=0.0):
        return any(d[0] - margin <= s <= d[3] + margin for d in self.drops)


def smoothstep(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def beam(b, p0, p1, width, height, mat, z_offset=0.0):
    """Box from p0 to p1 (centre line), `width` horizontal, `height` in the vertical plane of the run."""
    d = p1 - p0
    if d.length < 1e-6:
        return
    x = d.normalized()
    side = Vector((-x.y, x.x, 0.0))
    if side.length < 1e-6:
        side = Vector((0, 1, 0))
    side.normalize()
    up = x.cross(side)
    rot = Matrix((x, side, up)).transposed()
    c = (p0 + p1) * 0.5 + Vector((0, 0, z_offset))
    b.oriented_box(c, (d.length + 0.004, width, height), rot, mat)


# --------------------------------------------------------------------------
# Static structure
# --------------------------------------------------------------------------

def track(path, coll, M):
    b = MeshBuilder()
    n = int(path.length / SWEEP_STEP)
    pts = [path.point(path.length * i / n) for i in range(n + 1)]
    last_yoke = -10.0
    for i in range(n):
        s = path.length * i / n
        a, c = pts[i], pts[i + 1]
        flat_a, flat_c = Vector((a.x, a.y, 0)), Vector((c.x, c.y, 0))
        # Power track: I-beam at constant height, carries the chain with its pusher dogs.
        beam(b, flat_a + Vector((0, 0, BEAM_TOP - 0.01)), flat_c + Vector((0, 0, BEAM_TOP - 0.01)), 0.10, 0.02,
             M["steel_blue"])
        beam(b, flat_a + Vector((0, 0, (BEAM_TOP + BEAM_BOTTOM) / 2)),
             flat_c + Vector((0, 0, (BEAM_TOP + BEAM_BOTTOM) / 2)), 0.016, BEAM_TOP - BEAM_BOTTOM, M["steel_blue"])
        beam(b, flat_a + Vector((0, 0, BEAM_BOTTOM + 0.01)), flat_c + Vector((0, 0, BEAM_BOTTOM + 0.01)), 0.10, 0.02,
             M["steel_blue"])
        # Free track: follows h(s), dips at the drop sections.
        beam(b, a, c, FREE_TRACK[0], FREE_TRACK[1], M["steel_grey"], z_offset=0.02)
        if not path.in_drop(s, 0.3) and s - last_yoke > 1.2:
            last_yoke = s
            b.box((a.x, a.y, (OH_RUN_Z + 0.06 + BEAM_BOTTOM) / 2), (0.05, 0.18, BEAM_BOTTOM - OH_RUN_Z - 0.06),
                  M["steel_grey"])
    make_object("Overhead_Track", b.to_mesh("Overhead_TrackMesh"), coll, props={"noshadow": 1})


def hangers(path, coll, M):
    """Rods from the power track up to the roof purlins (north and south legs) or the booth roof."""
    b = MeshBuilder()
    x = OH_WEST_X + 0.6
    x0b = OH_BOOTH[0]
    while x < OH_EAST_X - 0.3:
        for y in (OH_NORTH_Y, OH_SOUTH_Y):
            top = OH_BOOTH_HEIGHT if (x > x0b and OH_BOOTH[2] < y < OH_BOOTH[3]) else PURLIN_Z
            b.cylinder_between((x, y, BEAM_TOP), (x, y, top), 0.014, M["steel_dark"], segments=6)
            b.box((x, y, top - 0.03), (0.12, 0.12, 0.06), M["steel_dark"])
            b.box((x, y, BEAM_TOP + 0.02), (0.08, 0.14, 0.04), M["steel_dark"])
        x += HANGER_STEP
    y = OH_NORTH_Y - OH_TURN_RADIUS - 0.3
    while y > OH_SOUTH_Y + OH_TURN_RADIUS:  # east straight under the booth roof
        b.cylinder_between((OH_EAST_X, y, BEAM_TOP), (OH_EAST_X, y, OH_BOOTH_HEIGHT), 0.014, M["steel_dark"],
                           segments=6)
        y -= 1.4
    make_object("Overhead_Hangers", b.to_mesh("Overhead_HangersMesh"), coll, props={"noshadow": 1})


def drive_and_takeup(coll, M):
    b = MeshBuilder()
    y = OH_NORTH_Y
    x = OH_DRIVE_X
    b.box((x, y, (BEAM_BOTTOM + BEAM_TOP) / 2 + 0.02), (1.4, 0.36, 0.30), M["machine_blue"], 0.01)  # caterpillar
    b.box((x + 0.2, y + 0.35, BEAM_TOP + 0.05), (0.40, 0.34, 0.30), M["steel_dark"], 0.01)  # gearbox
    b.cylinder((x - 0.2, y + 0.35, BEAM_TOP + 0.05), 0.13, 0.42, M["machine_blue"], axis="X", segments=16)  # motor
    b.box((x, y + 0.2, BEAM_TOP + 0.22), (1.0, 0.7, 0.04), M["steel_dark"])  # mounting plate to the hangers
    for sx in (-0.45, 0.45):
        b.cylinder_between((x + sx, y + 0.2, BEAM_TOP + 0.24), (x + sx, y + 0.2, PURLIN_Z), 0.02, M["steel_dark"],
                           segments=6)
    make_object("Overhead_DriveUnit", b.to_mesh("Overhead_DriveUnitMesh"), coll)
    # Take-up at the south-west turn: sliding turn frame on rails, tension springs to a fixed anchor.
    b = MeshBuilder()
    cx, cy = OH_WEST_X + OH_TURN_RADIUS, OH_SOUTH_Y + OH_TURN_RADIUS
    z = BEAM_TOP + 0.1
    b.box((cx - 0.4, cy - 0.4, z), (1.2, 1.2, 0.06), M["steel_grey"])
    for dy in (-0.5, 0.3):
        b.box((cx + 0.5, cy + dy, z), (1.0, 0.06, 0.08), M["steel_dark"])  # slide rails
        b.cylinder_between((cx + 0.2, cy + dy, z + 0.1), (cx + 0.9, cy + dy, z + 0.1), 0.04, M["safety_yellow"],
                           segments=10)  # springs
    b.box((cx + 1.0, cy - 0.1, z + 0.05), (0.08, 1.0, 0.2), M["steel_dark"])
    b.cylinder_between((cx + 1.0, cy - 0.1, z + 0.1), (cx + 1.0, cy - 0.1, PURLIN_Z), 0.02, M["steel_dark"],
                       segments=6)
    make_object("Overhead_TakeUp", b.to_mesh("Overhead_TakeUpMesh"), coll)


def lift_frame(name, coll, M, x, ys, rails, rail_east=None):
    """Portal around a drop section: four posts, headers, bracing; floor guard rails on `rails` sides."""
    y0, y1 = min(ys) - 0.15, max(ys) + 0.15
    xs = (x - 0.45, x + 0.45)
    b = MeshBuilder()
    for px in xs:
        for py in (y0, y1):
            b.box((px, py, LIFT_TOP / 2), (LIFT_POST, LIFT_POST, LIFT_TOP), M["safety_yellow"])
            b.box((px, py, 0.01), (0.22, 0.22, 0.02), M["steel_dark"])
        b.box((px, (y0 + y1) / 2, LIFT_TOP), (LIFT_POST, y1 - y0 + LIFT_POST, 0.12), M["safety_yellow"])
        b.box((px, (y0 + y1) / 2, 2.4), (0.05, y1 - y0, 0.06), M["safety_yellow"])
    for py in (y0, y1):
        b.box((x, py, LIFT_TOP), (0.9 + LIFT_POST, LIFT_POST, 0.12), M["safety_yellow"])
    # Guard rails at the floor: the drop zone is fenced, people and AGVs pass outside it.
    gx0, gx1 = xs[0] - 0.05, (xs[1] + 0.35 if rail_east is None else rail_east)
    gy0, gy1 = y0 - 0.1, y1 + 0.1
    sides = {"N": ((gx0, gy1), (gx1, gy1)), "S": ((gx0, gy0), (gx1, gy0)), "E": ((gx1, gy0), (gx1, gy1)),
             "W": ((gx0, gy0), (gx0, gy1))}
    for key in rails:
        (ax, ay), (bx, by) = sides[key]
        length = math.hypot(bx - ax, by - ay)
        posts = max(2, int(length / 1.2) + 1)
        for i in range(posts):
            t = i / (posts - 1)
            px, py = ax + (bx - ax) * t, ay + (by - ay) * t
            b.box((px, py, RAIL_HEIGHTS[1] / 2), (0.05, 0.05, RAIL_HEIGHTS[1]), M["safety_yellow"])
        for h in RAIL_HEIGHTS:
            b.cylinder_between((ax, ay, h), (bx, by, h), 0.022, M["safety_yellow"], segments=8)
    b.box_minmax((gx0, gy0, 0.0), (gx1, gy1, 0.004), M["hazard"])
    return make_object(name, b.to_mesh(name + "Mesh"), coll, props={"obstacle": 1})


def booth(coll, M):
    x0, x1, y0, y1 = OH_BOOTH
    H = OH_BOOTH_HEIGHT
    w = BOOTH_WALL
    open_x = (OH_EAST_X - 0.55, OH_EAST_X + 0.55)
    # South wall (with the line sign) and north wall (carrier entry opening at the top).
    b = MeshBuilder()
    b.box_minmax((x0, y0, 0), (x1, y0 + w, H), M["booth_panel"])
    make_object("Overhead_BoothWallS", b.to_mesh("Overhead_BoothWallSMesh"), coll, props={"obstacle": 1})
    b = MeshBuilder()
    b.box_minmax((x0, y1 - w, 0), (open_x[0], y1, H), M["booth_panel"])
    b.box_minmax((open_x[1], y1 - w, 0), (x1, y1, H), M["booth_panel"])
    b.box_minmax((open_x[0], y1 - w, 0), (open_x[1], y1, TRACK_OPENING_Z), M["booth_panel"])
    make_object("Overhead_BoothWallN", b.to_mesh("Overhead_BoothWallNMesh"), coll, props={"obstacle": 1})
    # East wall: dry filter bank (exhaust side of the spray zone).
    b = MeshBuilder()
    b.box_minmax((x1 - 0.15, y0, 0), (x1, y1, H), M["booth_panel"])
    b.box_minmax((x1 - 0.17, y0 + 0.2, 0.5), (x1 - 0.15, y1 - 0.2, H - 0.3), M["filter_media"])
    yy = y0 + 0.2
    while yy <= y1 - 0.2 + 1e-6:
        b.box((x1 - 0.18, yy, (0.5 + H - 0.3) / 2), (0.03, 0.04, H - 0.8), M["steel_grey"])
        yy += 0.6
    for zz in (0.5, 1.9, 3.3, H - 0.3):
        b.box((x1 - 0.18, (y0 + y1) / 2, zz), (0.03, y1 - y0 - 0.4, 0.04), M["steel_grey"])
    make_object("Overhead_BoothFilterWall", b.to_mesh("Overhead_BoothFilterWallMesh"), coll, props={"obstacle": 1})
    # West face: open front below BOOTH_OPEN_FRONT, header above with the carrier exit opening.
    b = MeshBuilder()
    exit_y = (OH_SOUTH_Y - 0.45, OH_SOUTH_Y + 0.45)
    b.box_minmax((x0, exit_y[1], BOOTH_OPEN_FRONT), (x0 + w, y1, H), M["booth_panel"])
    b.box_minmax((x0, y0, BOOTH_OPEN_FRONT), (x0 + w, exit_y[1], TRACK_OPENING_Z), M["booth_panel"])
    for py in (y0 + 0.05, y1 - 0.05):
        b.box((x0 + 0.05, py, BOOTH_OPEN_FRONT / 2), (0.1, 0.1, BOOTH_OPEN_FRONT), M["steel_grey"])
    make_object("Overhead_BoothHeader", b.to_mesh("Overhead_BoothHeaderMesh"), coll)
    # Roof with exhaust fan housings.
    b = MeshBuilder()
    b.box_minmax((x0, y0, H - 0.08), (x1, y1, H), M["booth_panel"])
    for fx, fy in FAN_POSITIONS:
        b.cylinder((fx, fy, H + 0.25), 0.42, 0.5, M["galvanised"], segments=24)
        b.cylinder((fx, fy, H + 0.52), 0.48, 0.04, M["steel_dark"], segments=24)
    make_object("Overhead_BoothRoof", b.to_mesh("Overhead_BoothRoofMesh"), coll, props={"roof": 1, "noshadow": 1})
    # Lit interior: light strips under the roof and on the north and south walls.
    b = MeshBuilder()
    for lx in (9.6, 10.7):
        b.box((lx, (y0 + y1) / 2, H - 0.12), (0.18, y1 - y0 - 0.6, 0.04), M["lamp"])
    for ly in (y0 + w + 0.02, y1 - w - 0.02):
        b.box(((x0 + x1) / 2 - 0.3, ly, 2.2), (x1 - x0 - 1.2, 0.03, 0.12), M["lamp"])
    make_object("Overhead_BoothLights", b.to_mesh("Overhead_BoothLightsMesh"), coll, props={"noshadow": 1})
    # Spray guns on a manifold column west of the track at the coat stop; epoxy floor.
    b = MeshBuilder()
    gy = OH_SPRAY_ZONE[1]
    gx = OH_EAST_X - 0.65
    b.box((gx, gy, (2.9 + H) / 2), (0.12, 0.12, H - 2.9), M["machine_grey"])
    for gz in (3.55, 3.7, 3.85):
        for dy in (-0.25, 0.25):
            b.cylinder_between((gx, gy + dy, gz), (gx + 0.22, gy + dy, gz), 0.025, M["chrome"], segments=8)
    b.box_minmax((x0 + w, y0 + w, 0.0), (x1 - 0.15, y1 - w, 0.006), M["epoxy"])
    make_object("Overhead_BoothSprayGuns", b.to_mesh("Overhead_BoothSprayGunsMesh"), coll)
    # Line sign on the south wall, facing south.
    sx, sy, sz = (x0 + x1) / 2, y0 - 0.03, 4.3
    b = MeshBuilder()
    b.box((sx, sy, sz), (2.8, 0.04, 0.42), M["sign_board"], 0.01)
    b.box((sx, sy, sz - 0.22), (2.8, 0.045, 0.03), M["safety_yellow"])
    make_object("Overhead_Sign", b.to_mesh("Overhead_SignMesh"), coll)
    me = text_mesh("Overhead_SignTextMesh", "FINISHING LINE", 0.2, M["sign_text"], extrude=0.002)
    rotate_mesh_x90(me)
    make_object("Overhead_SignText", me, coll, location=(sx, sy - 0.025, sz))


def stands(coll, M):
    # Unload stand under the unload drop (frame bottom at OH_TABLE_Z).
    stop_y = (OH_UNLOAD_DROP[1] + OH_UNLOAD_DROP[2]) / 2
    fl, fw, _ = OH_FRAME
    b = MeshBuilder()
    b.box((OH_EAST_X, stop_y, OH_TABLE_Z - 0.02), (fw + 0.1, fl + 0.1, 0.04), M["steel_grey"])
    for sx in (-1, 1):
        for sy in (-1, 1):
            b.box((OH_EAST_X + sx * fw / 2, stop_y + sy * fl / 2, (OH_TABLE_Z - 0.04) / 2), (0.05, 0.05,
                  OH_TABLE_Z - 0.04), M["steel_grey"])
    make_object("Overhead_UnloadStand", b.to_mesh("Overhead_UnloadStandMesh"), coll, props={"obstacle": 1})
    # Rack: two bays, three shelves, long axis of the frames north-south.
    rx0, rx1 = RACK_DEPTH_X
    b = MeshBuilder()
    yb0 = min(OH_RACK_BAYS_Y) - 0.62
    yb1 = max(OH_RACK_BAYS_Y) + 0.62
    top = max(OH_RACK_LEVELS_Z) + OH_FRAME[2] + 0.3
    for px in (rx0, rx1):
        for py in (yb0, (OH_RACK_BAYS_Y[0] + OH_RACK_BAYS_Y[1]) / 2, yb1):
            b.box((px, py, top / 2), (0.06, 0.06, top), M["machine_blue"])
    for z in OH_RACK_LEVELS_Z:
        for py in OH_RACK_BAYS_Y:
            b.box(((rx0 + rx1) / 2, py, z - 0.02), (rx1 - rx0, 1.12, 0.04), M["steel_grey"])
    make_object("Overhead_Rack", b.to_mesh("Overhead_RackMesh"), coll, props={"obstacle": 1})


# --------------------------------------------------------------------------
# Moving parts
# --------------------------------------------------------------------------

def frame_mesh(M):
    """Welded frame of square tubes; origin at the carrier running point, hung OH_HOOK_DROP below it."""
    L, W, H = OH_FRAME
    t = OH_FRAME_TUBE
    top = -OH_HOOK_DROP
    bot = top - H
    mat = M["frame_steel"]
    b = MeshBuilder()
    for z in (bot + t / 2, top - t / 2):
        for sy in (-1, 1):
            b.box((0, sy * (W / 2 - t / 2), z), (L, t, t), mat)
        for sx in (-1, 1):
            b.box((sx * (L / 2 - t / 2), 0, z), (t, W - 2 * t, t), mat)
    for sx in (-1, 1):
        for sy in (-1, 1):
            b.box((sx * (L / 2 - t / 2), sy * (W / 2 - t / 2), (bot + top) / 2), (t, t, H - 2 * t), mat)
        b.box((sx * 0.35, 0, top - t / 2), (t, W - 2 * t, t), mat)  # lifting cross tubes
        b.cylinder((sx * 0.35, 0, top + 0.02), 0.03, 0.012, mat, axis="X", segments=10)  # lugs
    b.box((0, 0, bot + t / 2), (L - 2 * t, t, t), mat)
    return b.to_mesh("Overhead_FrameMesh")


def carrier_mesh(M):
    """Front and rear trolley in the free track, load bar, two hanger rods, spreader and hooks."""
    b = MeshBuilder()
    for sx in (-0.35, 0.35):
        b.box((sx, 0, 0.0), (0.22, 0.10, 0.08), M["steel_dark"])
        b.box((sx, 0, -0.10), (0.04, 0.04, 0.14), M["steel_dark"])
        b.box((sx, 0, -OH_HOOK_DROP + 0.03), (0.03, 0.08, 0.04), M["steel_dark"])  # hook body
    b.box((0.35, 0, 0.1), (0.04, 0.03, 0.10), M["steel_dark"])  # pusher dog lever to the chain
    b.box((0, 0, -0.07), (0.9, 0.05, 0.04), M["steel_dark"])  # load bar
    b.box((0, 0, -0.17), (1.0, 0.06, 0.04), M["safety_yellow"])  # spreader
    return b.to_mesh("Overhead_CarrierMesh")


def build_overhead(factory, machines, M, markers):
    path = Path()

    def mark(name, p):
        make_empty(name, factory, location=tuple(p), parent=markers)

    for k, seg in enumerate(path.segments):
        for j, p in enumerate(seg):
            mark(f"Path_OH_S{k}_P{j}", p)
    bottom = OH_HOOK_Z + OH_HOOK_DROP
    for key, x, ys in (("Load", OH_WEST_X, OH_LOAD_DROP), ("Unload", OH_EAST_X, OH_UNLOAD_DROP)):
        mark(f"Spot_OH_{key}_In", (x, ys[0], OH_RUN_Z))
        mark(f"Spot_OH_{key}_FlatA", (x, ys[1], bottom))
        mark(f"Spot_OH_{key}_FlatB", (x, ys[2], bottom))
        mark(f"Spot_OH_{key}_Out", (x, ys[3], OH_RUN_Z))
    mark("Spot_OH_Booth_In", (OH_EAST_X, OH_SPRAY_ZONE[0], OH_RUN_Z))
    mark("Spot_OH_Coat", (OH_EAST_X, OH_SPRAY_ZONE[1], OH_RUN_Z))
    mark("Spot_OH_Booth_Out", (OH_EAST_X, OH_SPRAY_ZONE[2], OH_RUN_Z))
    mark("Label_Finishing", ((OH_BOOTH[0] + OH_BOOTH[1]) / 2, OH_BOOTH[2], OH_BOOTH_HEIGHT + 0.7))

    track(path, factory, M)
    hangers(path, factory, M)
    drive_and_takeup(factory, M)
    lift_frame("Overhead_LoadLift", factory, M, OH_WEST_X, (OH_LOAD_DROP[0], OH_LOAD_DROP[3]), ("N", "S", "E"))
    lift_frame("Overhead_UnloadLift", factory, M, OH_EAST_X, (OH_UNLOAD_DROP[0], OH_UNLOAD_DROP[3]), ("N", "S"),
               rail_east=OH_BOOTH[1] - 0.2)
    booth(factory, M)
    stands(factory, M)

    frame = frame_mesh(M)
    carrier = carrier_mesh(M)
    count = int(path.length // OH_CARRIER_PITCH)
    for i in range(count):
        s = path.length * i / count
        p = path.point(s)
        q = path.point(s + 0.01)
        yaw = math.atan2(q.y - p.y, q.x - p.x)
        c = make_object(f"Overhead_Carrier_{i:02d}", carrier, machines, location=tuple(p), rotation_z=yaw,
                        props={"dynamic": 1, "noshadow": 1})
        make_object(f"Overhead_Carrier_{i:02d}_Frame", frame, machines, parent=c, props={"dynamic": 1})
    stand_z = OH_TABLE_Z + OH_FRAME[2] + OH_HOOK_DROP
    load_y = (OH_LOAD_DROP[1] + OH_LOAD_DROP[2]) / 2
    unload_y = (OH_UNLOAD_DROP[1] + OH_UNLOAD_DROP[2]) / 2
    make_object("Overhead_LoadFrame", frame, machines, location=(OH_WEST_X, load_y, stand_z), rotation_z=math.pi / 2,
                props={"dynamic": 1})
    make_object("Overhead_UnloadFrame", frame, machines, location=(OH_EAST_X, unload_y, stand_z),
                rotation_z=-math.pi / 2, props={"dynamic": 1})
    rx = (RACK_DEPTH_X[0] + RACK_DEPTH_X[1]) / 2
    for k in range(RACK_SLOTS):
        bay, level = divmod(k, len(OH_RACK_LEVELS_Z))
        z = OH_RACK_LEVELS_Z[level] + OH_FRAME[2] + OH_HOOK_DROP
        make_object(f"Overhead_RackFrame_{k}", frame, machines, location=(rx, OH_RACK_BAYS_Y[bay], z),
                    rotation_z=math.pi / 2, props={"dynamic": 1})
    b = MeshBuilder()
    for a in range(4):
        ang = a * math.pi / 2 + 0.3
        b.oriented_box((0.18 * math.cos(ang), 0.18 * math.sin(ang), 0), (0.34, 0.1, 0.012),
                       Matrix.Rotation(ang, 3, "Z") @ Matrix.Rotation(0.35, 3, "X"), M["steel_dark"])
    b.cylinder((0, 0, 0), 0.06, 0.08, M["steel_dark"], segments=12)
    blades = b.to_mesh("Overhead_FanMesh")
    for i, (fx, fy) in enumerate(FAN_POSITIONS):
        make_object(f"Overhead_BoothFan_{i}", blades, machines, location=(fx, fy, OH_BOOTH_HEIGHT + 0.35),
                    props={"dynamic": 1, "noshadow": 1})
    print(f"overhead: loop {path.length:.3f} m, {count} carriers")
