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
    "NE": (18.85, 10.2), "N1": (6.0, 10.2), "N2": (-6.0, 10.2), "N3": (-11.8, 10.2),
    "RawPick": (-14.5, 10.2), "RawWest": (-17.4, 10.0), "RawDrop": (-17.4, 7.4), "Park1": (-14.5, 7.9),
}

# Guide-path segments; each becomes two directed lanes (AGVLane_<a>_<b>, AGVLane_<b>_<a>).
AGV_SEGMENTS = (
    ("Dock1", "JD1"), ("Dock2", "JD2"), ("Dock3", "JD3"), ("JD1", "JD2"), ("JD2", "JD3"),
    ("JD3", "WSE1"), ("WSE1", "WSE2"), ("WSE2", "PalletSouth"), ("PalletSouth", "PalletPick"),
    ("PalletPick", "PalletNorth"), ("PalletNorth", "FGNorth"), ("FGNorth", "FinishedDrop"),
    ("PalletNorth", "NE"), ("NE", "N1"), ("N1", "N2"), ("N2", "N3"), ("N3", "RawPick"),
    ("RawPick", "Park1"), ("RawPick", "RawWest"), ("RawWest", "RawDrop"),
)
