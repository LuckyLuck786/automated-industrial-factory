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
