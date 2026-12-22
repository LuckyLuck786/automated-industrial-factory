"""Factory floor plan: the single source of truth for every station position.

Blender coordinates: metres, +Z up, +X east, +Y north. The glTF exporter
converts to OpenGL's +Y-up frame as (x, y, z) -> (x, z, -y). The C/OpenGL
application never hard-codes these numbers; it reads the exported marker
empties (Path_*, Spot_*, Label_*, Lamp_*) from factory.glb.
"""

# Building shell
BUILDING_X = (-26.0, 26.0)
BUILDING_Y = (-17.0, 17.0)
BUILDING_HEIGHT = 10.0
COLUMN_X = (-18.0, -10.0, -2.0, 6.0, 14.0, 22.0)

# Conveyors: transport surface height and paths (start, end) along the flow.
BELT_TOP = 0.90
BELT_WIDTH = 0.62
C1 = ((-17.5, 6.0), (-9.15, 6.0))   # raw material infeed -> Robot01
C2 = ((-6.95, 6.0), (2.85, 6.0))    # CNC outfeed -> Robot02
C3 = ((5.15, 6.0), (15.0, 6.0))     # assembly outfeed -> inspection -> sorting
CURVE_RADIUS = 1.6
CURVE_CENTER = (15.0, 4.4)          # 90-degree roller curve from east to south
C4 = ((16.6, 4.4), (16.6, -7.6))    # packaging line -> palletiser

# Robot cells (base centre, yaw in degrees: 0 = arm points +X at J1 = 0)
ROBOTS = {
    "Robot01": ((-8.0, 6.0), 90.0),
    "Robot02": ((4.0, 6.0), 90.0),
}

# Work positions (x, y); heights come from the machine tables / belt.
CNC_CENTER = (-8.0, 8.3)
CNC_FIXTURE = (-8.0, 7.45)
ASM_FIXTURE = (4.0, 7.45)
CAP_FEEDER = (5.15, 7.15)
INSPECT_X = 9.0
SORTER_X = 12.5
REJECT_BIN = (12.5, 7.55)
PACKAGE_Y = -1.0
PALLET_CENTER = (18.85, -7.35)

# Zones (x0, x1, y0, y1)
RAW_STORAGE = (-25.5, -18.5, 2.5, 16.5)
FINISHED_GOODS = (20.0, 25.5, -16.5, -4.5)
CONTROL_ROOM = (-25.5, -17.0, -16.5, -9.0)
MAINTENANCE = (-6.0, 4.0, -16.5, -12.0)

STATION_LABELS = {
    "Label_RawStorage": ((-22.0, 9.5, 4.2), "RAW MATERIAL STORAGE"),
    "Label_Picking": ((-8.0, 4.3, 3.0), "ROBOT 01 PICKING CELL"),
    "Label_CNC": ((-8.0, 8.3, 3.2), "CNC MACHINING 01"),
    "Label_Assembly": ((4.0, 7.2, 3.0), "ROBOTIC ASSEMBLY"),
    "Label_Inspection": ((9.0, 6.0, 2.9), "QUALITY INSPECTION"),
    "Label_Sorting": ((12.5, 6.3, 2.5), "AUTOMATED SORTING"),
    "Label_Packaging": ((16.6, -1.0, 3.0), "PACKAGING"),
    "Label_Palletizing": ((18.0, -7.4, 3.4), "PALLETISING"),
    "Label_FinishedGoods": ((22.8, -10.5, 4.2), "FINISHED GOODS"),
    "Label_ControlRoom": ((-21.2, -12.8, 3.4), "CONTROL ROOM"),
    "Label_Maintenance": ((-1.0, -14.2, 2.8), "MAINTENANCE"),
}


# ---------------------------------------------------------------------------
# AGV fleet (feature 01): guide-path roadmap, docks, handoff spots
# ---------------------------------------------------------------------------
# Under-ride AGVs carry pallets and raw bins that rest on stands. A load sits
# on two rails at AGV_STAND_TOP; the AGV (deck top AGV_DECK_TOP) drives
# between the rails and lifts its deck by AGV_LIFT to take the load.
AGV_COUNT = 3
AGV_SIZE = (1.30, 0.90)            # chassis length (along heading), width
AGV_DECK_TOP = 0.35                # deck top with the lift down
AGV_LIFT = 0.10                    # lift deck stroke
AGV_STAND_TOP = 0.40               # rail top of pallet and bin stands
AGV_PALLET_DECK_Z = 0.55           # pallet deck top on a stand (stand + 0.15 m pallet)
AGV_PALLET_GAP_HALF = 0.75         # half width of the AGV openings in the palletiser fence
AGV_DOCKS = ((7.0, -15.6), (9.0, -15.6), (11.0, -15.6))
AGV_FG_BUFFER = ((25.05, -9.98), (25.05, -11.25))  # outbound pallets moved off the drop stand
AGV_FORKLIFT_PARK = ((25.1, -3.1), 90.0)            # finished-goods forklift, clear of the corridor

# Roadmap nodes (x, y). Name prefixes tell the C side what a node is for:
# Dock = charger, Park = idle spot, PalletPick / FinishedDrop / RawPick / RawDrop =
# handoff spots, everything else is a waypoint. Exported as Spot_AGV_<name>.
AGV_NODES = {
    "Dock1": AGV_DOCKS[0], "Dock2": AGV_DOCKS[1], "Dock3": AGV_DOCKS[2],
    "JD1": (7.0, -11.3), "JD2": (9.0, -11.3), "JD3": (11.0, -11.3),
    "WSE1": (14.2, -11.3), "WSE2": (14.2, -9.5),
    "PalletSouth": (18.85, -9.5), "PalletPick": PALLET_CENTER, "PalletNorth": (18.85, -4.8),
    "FGNorth": (23.1, -4.8), "FinishedDrop": (23.1, -11.0),
    "NE": (18.85, 10.2), "N1": (6.0, 10.2), "N2": (-6.0, 10.2), "N3": (-11.8, 10.2), "Park1": (6.0, 12.2),
    "NW1": (-11.8, 7.8), "RawJ": (-14.5, 7.8),
    # End-on under the AS/RS outbound P&D lane (frame ends at y 10.25): the AGV nose stops at the lane end.
    "RawPick": (-14.5, 10.25 - AGV_SIZE[0] / 2),
    # C1 load point, approached heading west (rails along x) beside the raw staging pallets.
    "RawDrop": (-17.4, 7.4),
}
AGV_STANDS_ALONG_X = ("RawDrop",)  # stands whose rails run east-west

# Guide-path segments; each becomes two directed lanes (AGVLane_<a>_<b>, AGVLane_<b>_<a>).
AGV_SEGMENTS = (
    ("Dock1", "JD1"), ("Dock2", "JD2"), ("Dock3", "JD3"), ("JD1", "JD2"), ("JD2", "JD3"),
    ("JD3", "WSE1"), ("WSE1", "WSE2"), ("WSE2", "PalletSouth"), ("PalletSouth", "PalletPick"),
    ("PalletPick", "PalletNorth"), ("PalletNorth", "FGNorth"), ("FGNorth", "FinishedDrop"),
    ("PalletNorth", "NE"), ("NE", "N1"), ("N1", "N2"), ("N2", "N3"), ("N1", "Park1"),
    ("N3", "NW1"), ("NW1", "RawJ"), ("RawJ", "RawPick"), ("RawJ", "RawDrop"),
)
# ---------------------------------------------------------------------------
# Feature 2: workers. Walkway graph nodes (exported as Spot_Worker_<name>
# markers on the floor) and the light curtains across the robot-cell gates.
# Routes and schedules over these nodes live in src/workers.c.
# ---------------------------------------------------------------------------
WORKER_WAYPOINTS = {
    "Op_Door": (-16.4, -10.3),        # outside the control-room glazing, by the e-stop panel
    "Walk_South": (-16.0, -9.2),      # north-south walkway x -17..-15
    "Walk_Junction": (-16.0, -11.3),
    "Aisle_West": (-16.0, 1.1),       # main aisle, north lane (columns at y = 0)
    "Aisle_C1": (-13.5, 1.1),
    "Line_C1": (-13.5, 4.6),          # operator check point south of infeed C1
    "Aisle_Cell01": (-8.0, 1.1),
    "Gate01": (-8.0, 2.9),            # wait here for the Robot 01 protective stop
    "Cell01_Work": (-8.0, 4.4),
    "Aisle_Cell02": (4.0, 1.1),
    "Gate02": (4.0, 2.9),
    "Cell02_Work": (4.0, 4.4),
    "Aisle_Inspect": (9.0, 1.1),
    "Inspect": (9.0, 4.4),
    "Aisle_Sort": (12.5, 1.1),
    "Sort": (12.5, 4.4),
    "Aisle_East": (14.2, 1.1),
    "Pack": (14.9, -1.0),
    "Pallet_West": (15.0, -7.4),
    "Maint_South": (-6.6, -11.3),
    "Maint_Entry": (-6.6, -15.15),
    "Maint_Bench": (-4.4, -15.15),
}
# Light curtain emitter (A) and receiver (B) inside the south gate openings.
LIGHT_CURTAINS = {
    "01": ((-8.36, 3.7), (-7.64, 3.7)),
    "02": ((3.64, 3.7), (4.36, 3.7)),
}
LIGHT_CURTAIN_HEIGHT = (0.15, 1.75)
# Where each worker model stands in the .blend (the simulation moves them).
WORKER_START = {"Worker01": "Op_Door", "Worker02": "Maint_Bench", "Worker03": "Inspect", "Worker04": "Aisle_West"}
# --------------------------------------------------------------------------
# AS/RS high-bay store (feature 3): one stacker-crane aisle along X between a
# south and a north single-deep rack row; P&D lanes through the south row.
# --------------------------------------------------------------------------
ASRS_AREA = (-18.0, -11.0, 11.0, 15.0)      # x0, x1, y0, y1
ASRS_BAYS = 7
ASRS_LEVELS = 6
ASRS_BAY_PITCH = 0.85
ASRS_BAY0_X = -14.5 - 3 * ASRS_BAY_PITCH    # bay 3 is the outbound P&D bay at x = -14.5
ASRS_LEVEL0 = 1.40                          # seat (bin bottom) of the lowest storage level
ASRS_LEVEL_PITCH = 0.75
ASRS_AISLE_Y = 13.0
ASRS_SOUTH_ROW = (11.15, 12.35)             # rack frame back, aisle face
ASRS_NORTH_ROW = (13.65, 14.85)             # aisle face, rack frame back
ASRS_SLOT_Y = (11.75, 14.25)                # bin centre depth: south, north
ASRS_RACK_TOP = 5.90
ASRS_RAIL_X = (-17.9, -11.1)                # floor and top guide rail ends
ASRS_LANE_TOP = 0.75                        # P&D roller top = bin bottom
ASRS_OUT_X = -14.5                          # outbound lane (AGV pick-up)
ASRS_IN_X = ASRS_OUT_X - ASRS_BAY_PITCH     # inbound lane in the next bay west
ASRS_PD = (-14.5, 10.7)                     # AGV contract: outbound bin waits here
ASRS_LANE_END_Y = 10.25                     # discharge end of both lanes
ASRS_BIN = (0.60, 0.80, 0.42)               # tote: x width, y depth, height
# Feature 04: robotic arc-welding cell (fenced x -14.0..-7.5, y -9.5..-3.0)
# ---------------------------------------------------------------------------
WELD_CELL = (-14.0, -7.5, -9.5, -3.0)          # fence (x0, x1, y0, y1)
WELD_LOAD_OPENING = (-7.05, -5.35)             # light-curtain opening in the east fence (y0, y1)
WELD_GATE_X = -11.0                            # personnel gate in the south fence
WELD_ROBOT = ((-11.75, -6.2), 0.0)             # Robot03 base, yaw (arm points east at J1 = 0)
WELD_TURNTABLE = (-9.6, -6.2)                  # positioner axis
WELD_DECK_TOP = 0.70
WELD_DECK_RADIUS = 1.38
WELD_FIXTURE_OFFSET = 0.90                     # fixture centres east / west of the axis
WELD_SUPPORT_TOP = 0.82                        # frame feet rest here
WELD_SCREEN_TOP = 2.20
WELD_STAND = (-7.0, -6.2)                      # hand-off stand (contract with the overhead conveyor)
WELD_STAND_TOP = 0.90
WELD_SHUTTLE_PARK_X = -7.6                     # frame centre with the forks parked clear of the deck
WELD_POWER_SOURCE = (-13.0, -7.6)
WELD_FUME_COLUMN = (-13.4, -4.2)
WELD_HOOD = (-10.5, -6.2, 2.5)                 # hood skirt bottom above the robot-side fixture
WELD_LABEL = (-10.75, -3.3, 2.7)
# --------------------------------------------------------------------------
# Overhead power-and-free conveyor and finishing booth (feature 5). Free-track
# running line (trolley wheels) is a clockwise rounded rectangle seen from
# above: north on the west side (load), south on the east side (booth).
# The C side rebuilds the path from Path_OH_S<k>_P<j> markers and the drop
# sections from Spot_OH_* markers; keep OH_* here as the only source.
# --------------------------------------------------------------------------
OH_WEST_X = -7.0            # west straight: load drop section over the hand-off stand
OH_EAST_X = 11.75           # east straight: through the booth
OH_NORTH_Y = -3.9
OH_SOUTH_Y = -9.6
OH_TURN_RADIUS = 0.8
OH_RUN_Z = 4.05             # free-track running line (power track I-beam above, to z 4.4)
OH_HOOK_DROP = 0.22         # hook tips below the running line
OH_HOOK_Z = 1.2             # hook height at the drop-section bottom
OH_FRAME = (1.0, 0.6, 0.3)  # carried steel frame: length (along travel), width, height
OH_FRAME_TUBE = 0.05
OH_TABLE_Z = 0.9            # stand top = frame bottom at the stations
OH_CARRIER_PITCH = 2.0      # must match OVERHEAD_CARRIER_PITCH in include/overhead.h
# Drop sections along the travel direction (y on the straight): ramp in, flat
# bottom start, flat bottom end, ramp out. The station stops mid-flat.
OH_LOAD_DROP = (-7.65, -6.4, -6.0, -4.75)       # travelling north on x = OH_WEST_X; stop at y -6.2
OH_UNLOAD_DROP = (-6.15, -7.35, -7.65, -8.8)    # travelling south on x = OH_EAST_X; stop at y -7.5
OH_BOOTH = (9.0, 12.5, -10.0, -5.0)             # x0, x1, y0, y1
OH_BOOTH_HEIGHT = 4.9
OH_SPRAY_ZONE = (-5.0, -5.55, -6.1)             # spray zone in, coat stop, spray zone out (y on OH_EAST_X)
OH_RACK_X = (9.3, 10.0)                         # unload rack inside the booth (open west front)
OH_RACK_BAYS_Y = (-7.1, -8.3)
OH_RACK_LEVELS_Z = (0.15, 0.85, 1.55)           # shelf tops
OH_DRIVE_X = 2.0                                # caterpillar drive on the north straight

# ---------------------------------------------------------------------------
# Feature 12: control-room video wall and andon board (render-to-texture screens)
# ---------------------------------------------------------------------------
ANDON_CENTER = (-2.0, 2.6, 4.0)                # screen centre, under the roof truss at x = -2
ANDON_SCREEN = (2.4, 0.9)                      # active area width, height (texture 1024 x 384)
ANDON_TRUSS_Z = 8.5                            # underside of the truss bottom chord

# --------------------------------------------------------------------------
# Feature 08: CNC tool magazine (orders, variants and changeovers)
# --------------------------------------------------------------------------
CNC_MAGAZINE_OFFSET = (-0.70, 0.10)  # magazine centre relative to CNC_FIXTURE (x, y): west side, in view through the door
CNC_MAGAZINE_RADIUS = 0.17           # pocket circle radius
CNC_MAGAZINE_DISC_Z = 1.31           # top of the carousel disc
CNC_TOOL_POCKETS = 8                 # must match TOOL_POCKETS in include/orders.h

# ---------------------------------------------------------------------------
# Infeed loader: gantry over the empties stack, the AGV raw drop stand and the
# start of conveyor C1 (all on x of the stand).
# ---------------------------------------------------------------------------
LOADER_BEAM_X = AGV_NODES["RawDrop"][0]
LOADER_BEAM_Z = 2.55                 # beam underside
LOADER_POST_Y = (5.0, 10.1)          # south and north posts
LOADER_REST_Y = AGV_NODES["RawDrop"][1]
LOADER_TOOL_Z = 1.60                 # tool face at rest = safe travel height
LOADER_STACK = (AGV_NODES["RawDrop"][0], 9.25)
