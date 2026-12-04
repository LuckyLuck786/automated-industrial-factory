"""Material library for the factory. Names are stable: the C renderer keys a
few behaviours on them (belt UV scrolling, alpha-masked fence, status lamps)."""

from common import material


def build_materials(tex):
    M = {}
    # Structure and floor
    M["concrete"] = material("M_ConcreteFloor", (1, 1, 1), 0.0, 0.62, image=tex["concrete"], uv_scale=4.0,
                            normal_image=tex["concrete_n"], normal_strength=0.8)
    M["asphalt"] = material("M_Asphalt", (1, 1, 1), 0.0, 0.9, image=tex["asphalt"], uv_scale=6.0)
    M["wall"] = material("M_WallCladding", (1, 1, 1), 0.35, 0.55, image=tex["wall"], uv_scale=1.0)
    M["roof"] = material("M_RoofDeck", (1, 1, 1), 0.35, 0.6, image=tex["roof"], uv_scale=1.0)
    M["plinth"] = material("M_ConcretePlinth", (0.50, 0.50, 0.49), 0.0, 0.85)
    M["shutter"] = material("M_RollerShutter", (1, 1, 1), 0.5, 0.45, image=tex["shutter"], uv_scale=1.0)
    M["steel_blue"] = material("M_StructuralSteelBlue", (0.13, 0.22, 0.34), 0.45, 0.45)
    M["steel_grey"] = material("M_SteelPaintedGrey", (0.36, 0.38, 0.40), 0.4, 0.5)
    M["steel_dark"] = material("M_SteelDark", (0.10, 0.105, 0.11), 0.6, 0.45)
    M["galvanised"] = material("M_GalvanisedSteel", (0.62, 0.64, 0.66), 0.9, 0.4, uv_scale=0.3,
                               normal_image=tex["checker_n"], normal_strength=1.0)  # diamond tread plate
    M["epoxy"] = material("M_EpoxyWorkZone", (0.26, 0.31, 0.30), 0.0, 0.35,
                          normal_image=tex["epoxy_n"], normal_strength=0.6)
    M["paint_yellow"] = material("M_FloorPaintYellow", (0.95, 0.72, 0.05), 0.0, 0.5)
    M["paint_white"] = material("M_FloorPaintWhite", (0.86, 0.86, 0.84), 0.0, 0.5)
    M["hazard"] = material("M_HazardStripes", (1, 1, 1), 0.0, 0.5, image=tex["hazard"], uv_scale=0.6)
    M["glass"] = material("M_Glass", (0.70, 0.82, 0.88), 0.0, 0.05, alpha=0.22)
    M["skylight"] = material("M_SkylightGlass", (0.78, 0.86, 0.92), 0.0, 0.05, alpha=0.35)

    # Machinery
    M["alu"] = material("M_BrushedAluminium", (1, 1, 1), 0.9, 0.32, image=tex["brushed"], uv_scale=0.8,
                          normal_image=tex["brushed_n"], normal_strength=1.0)
    M["chrome"] = material("M_Chrome", (0.80, 0.81, 0.83), 1.0, 0.15)
    M["machine_white"] = material("M_MachineWhite", (0.80, 0.81, 0.80), 0.1, 0.45)
    M["machine_grey"] = material("M_MachineGreyGreen", (0.40, 0.45, 0.44), 0.2, 0.5)
    M["machine_blue"] = material("M_MachineBlue", (0.10, 0.27, 0.46), 0.25, 0.45)
    M["robot_orange"] = material("M_RobotOrange", (0.86, 0.26, 0.025), 0.15, 0.40)
    M["robot_dark"] = material("M_RobotDarkGrey", (0.16, 0.17, 0.18), 0.4, 0.42)
    M["rubber"] = material("M_RubberBlack", (0.04, 0.04, 0.04), 0.0, 0.85, uv_scale=0.05,
                           normal_image=tex["rubber_n"], normal_strength=1.0)  # gripper pad nubs
    M["belt"] = material("M_BeltRubber", (1, 1, 1), 0.0, 0.8, image=tex["belt"], uv_scale=0.5)
    M["inspection_cover"] = material("M_InspectionCover", (0.55, 0.75, 0.85), 0.0, 0.08, alpha=0.30)
    M["fence"] = material("M_FenceMask", (1, 1, 1), 0.6, 0.5, image=tex["fence"], uv_scale=0.25,
                          alpha_from_image=True)
    M["safety_yellow"] = material("M_SafetyYellowPaint", (0.96, 0.72, 0.04), 0.1, 0.45)
    M["safety_red"] = material("M_SafetyRedPaint", (0.72, 0.07, 0.05), 0.1, 0.45)
    M["cabinet"] = material("M_ElectricalCabinet", (0.72, 0.73, 0.71), 0.2, 0.4)
    M["wood"] = material("M_PalletWood", (1, 1, 1), 0.0, 0.8, image=tex["wood"], uv_scale=1.0)
    M["cardboard"] = material("M_Cardboard", (1, 1, 1), 0.0, 0.85, image=tex["cardboard"], uv_scale=0.6,
                               normal_image=tex["cardboard_n"], normal_strength=1.0)
    M["tape"] = material("M_PackagingTape", (0.80, 0.62, 0.36), 0.0, 0.3)
    M["cast_iron"] = material("M_CastIronRaw", (0.24, 0.22, 0.21), 0.55, 0.78)
    M["machined"] = material("M_MachinedAluminium", (1, 1, 1), 0.95, 0.22, image=tex["brushed"], uv_scale=0.4,
                               normal_image=tex["brushed_n"], normal_strength=1.0)
    M["cap"] = material("M_CapPolymer", (0.90, 0.90, 0.90), 0.0, 0.35)
    M["defect"] = material("M_DefectScorch", (0.08, 0.03, 0.02), 0.0, 0.9)
    M["pipe_blue"] = material("M_PipeBlue", (0.10, 0.30, 0.62), 0.3, 0.4)
    M["pipe_red"] = material("M_PipeRed", (0.70, 0.10, 0.08), 0.3, 0.4)
    M["pipe_yellow"] = material("M_PipeYellow", (0.90, 0.70, 0.06), 0.3, 0.4)
    M["sign_board"] = material("M_SignBoard", (0.06, 0.08, 0.10), 0.2, 0.5)
    M["sign_text"] = material("M_SignText", (0.96, 0.96, 0.94), 0.0, 0.4)
    M["sign_text_yellow"] = material("M_SignTextYellow", (0.96, 0.74, 0.06), 0.0, 0.4)
    M["desk"] = material("M_DeskLaminate", (0.30, 0.31, 0.32), 0.0, 0.55)
    M["chair"] = material("M_ChairFabric", (0.08, 0.10, 0.13), 0.0, 0.9)
    M["red_tool"] = material("M_ToolCabinetRed", (0.62, 0.08, 0.06), 0.3, 0.4)

    # Emissive: lamps, screens and status beacons (beacon colour is driven at runtime)
    M["lamp"] = material("M_LampEmissive", (1.0, 0.96, 0.88), 0.0, 0.5, emission=(1.0, 0.95, 0.85),
                         emission_strength=6.0)
    M["screen_a"] = material("M_ScreenScadaA", (0.02, 0.02, 0.02), 0.0, 0.2,
                             emissive_image=tex["screen_a"], emission_strength=1.6)
    M["screen_b"] = material("M_ScreenScadaB", (0.02, 0.02, 0.02), 0.0, 0.2,
                             emissive_image=tex["screen_b"], emission_strength=1.6)
    M["status_lamp"] = material("M_StatusLamp", (0.20, 0.20, 0.20), 0.0, 0.3, emission=(0.2, 0.9, 0.3),
                                emission_strength=3.0)
    M["sensor_red"] = material("M_SensorRedLED", (0.6, 0.05, 0.03), 0.0, 0.3, emission=(1.0, 0.1, 0.05),
                               emission_strength=4.0)
    M["scan_light"] = material("M_ScanLightBar", (0.6, 0.8, 1.0), 0.0, 0.3, emission=(0.55, 0.80, 1.0),
                               emission_strength=5.0)
    M["ring_light"] = material("M_RingLight", (0.9, 0.95, 1.0), 0.0, 0.3, emission=(0.85, 0.92, 1.0),
                               emission_strength=4.0)

    # AGV fleet (feature 01)
    M["agv_body"] = material("M_AgvBody", (0.86, 0.62, 0.08), 0.2, 0.45)
    M["agv_guide"] = material("M_AgvGuidePaint", (0.10, 0.36, 0.72), 0.0, 0.7)
    M["agv_contact"] = material("M_AgvContactCopper", (0.72, 0.42, 0.22), 0.9, 0.3)
    # AS/RS (feature 3)
    M["tote_blue"] = material("M_ToteBlue", (0.08, 0.26, 0.52), 0.0, 0.55)
    # Welding cell (feature 04)
    M["weld_curtain"] = material("M_WeldCurtainOrange", (0.95, 0.38, 0.04), 0.0, 0.4, alpha=0.55)
    M["weld_bead"] = material("M_WeldBead", (0.30, 0.30, 0.31), 0.85, 0.55)
    M["weld_steel"] = material("M_WeldFrameSteel", (0.22, 0.23, 0.24), 0.75, 0.5)
    M["weld_copper"] = material("M_TorchCopper", (0.72, 0.42, 0.22), 1.0, 0.3)
    M["weld_blue"] = material("M_WelderBlue", (0.08, 0.24, 0.52), 0.3, 0.45)
    M["weld_led_green"] = material("M_LightCurtainLED", (0.05, 0.5, 0.1), 0.0, 0.3, emission=(0.1, 1.0, 0.2),
                                   emission_strength=3.0)
    # Overhead conveyor and finishing booth (feature 5). Frame colour is a runtime tint.
    M["frame_steel"] = material("M_OverheadFrame", (1.0, 1.0, 1.0), 0.55, 0.45)
    M["filter_media"] = material("M_BoothFilterMedia", (0.55, 0.56, 0.52), 0.0, 0.95)
    M["booth_panel"] = material("M_BoothPanelWhite", (0.74, 0.75, 0.74), 0.15, 0.5)
    # Video wall and andon board (feature 12): the emissive map is the live render-to-texture
    # target bound per node at run time; the white emission is only the strength.
    M["video_screen"] = material("M_VideoScreen", (0.015, 0.016, 0.018), 0.0, 0.25, emission=(1.0, 1.0, 1.0),
                                 emission_strength=1.2)
    M["andon_housing"] = material("M_AndonHousing", (0.05, 0.055, 0.06), 0.5, 0.5)
    return M
