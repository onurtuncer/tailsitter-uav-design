"""detail/colors.py -- one colour per function, shared by STEP export and renders."""

PALETTE = [  # first matching prefix wins
    (("board",), (0.82, 0.68, 0.47)),                                   # thrust stand: plywood
    (("beam", "post", "angle"), (0.78, 0.81, 0.84)),                    # thrust stand: aluminium frame
    (("shaft", "linear_bearing", "holder"), (0.60, 0.64, 0.68)),        # thrust stand: shaft, bearings, holders
    (("cell_",), (0.30, 0.69, 0.31)),                                   # load cells: green
    (("drum",), (0.16, 0.60, 0.56)),                                    # thrust stand drum: teal
    (("arm",), (0.93, 0.44, 0.13)),                                     # torque arm: orange
    (("bearing_base", "bearing_cap", "thrust_bracket", "torque_bracket"), (0.70, 0.60, 0.86)),  # stand mounts: lilac
    (("camera_module", "camera_computer"), (0.12, 0.50, 0.30)),         # camera and computer boards: green
    (("camera_cradle", "tilt_lever"), (0.93, 0.44, 0.13)),              # tilting parts: orange
    (("servo_arm_camera", "camera_pushrod", "camera_keeper"), (0.86, 0.22, 0.18)),   # linkage: red
    (("camera_frame", "camera_strap"), (0.70, 0.60, 0.86)),             # printed mounts: lilac
    (("nose_dome",), (0.72, 0.88, 0.97)),                               # clear dome: pale blue
    (("nose_ring", "pitot_mast", "pitot_block"), (0.16, 0.60, 0.56)),   # nose ring and pitot mount: teal
    (("strap_battery", "tape_", "pitot_tube"), (0.13, 0.14, 0.17)),     # straps, foam tape: black
    (("vane_root", "payload_plate"), (0.98, 0.62, 0.22)),               # printed parts that were aluminium: orange
    (("vane_keeper",), (0.93, 0.94, 0.95)),                              # nylon keepers: white
    (("aileron_coupler",), (0.98, 0.62, 0.22)),                         # servo-to-shaft coupler: orange
    (("aileron_liner",), (0.90, 0.72, 0.15)),                           # brass slot liner
    (("aileron_hinge",), (0.70, 0.60, 0.86)),                           # hinge beam: lilac
    (("aileron_shaft", "wing_pin", "wing_joint", "servo_arm", "vane_push", "bearing", "hinge"), (0.66, 0.69, 0.73)),  # linkage: grey metal
    (("lid",), (0.97, 0.73, 0.26)),                                     # access lid: amber
    (("shell",), (0.95, 0.93, 0.86)),                                   # lower shell: ivory
    (("aileron", "vane_T", "vane_B", "vane_L", "vane_R"), (0.86, 0.22, 0.18)),  # control surfaces: red
    (("spar", "strut", "stator", "leg"), (0.13, 0.14, 0.17)),  # carbon: black
    (("wing_root",), (0.70, 0.60, 0.86)),                               # PETG root plate: lilac
    (("wing",), (0.27, 0.56, 0.83)),                                    # wing: blue
    (("tailcone", "centerbody", "tail_fairing"), (0.16, 0.60, 0.56)),   # tail bodies: teal
    (("duct",), (0.20, 0.31, 0.55)),                                    # duct: navy
    (("propeller",), (0.93, 0.44, 0.13)),                               # rotating: orange
    (("motor_plate", "longeron", "crossbeam", "esc_cold", "vane_lever",
      "vane_shaft", "servo_horn"), (0.74, 0.77, 0.80)),                 # metal: silver
    (("motor",), (0.62, 0.14, 0.36)),                                   # motor: burgundy
    (("vane_cartridge", "battery_tray", "fc_tray", "gps_bridge", "saddle",
      "servo_strap", "servo_cover"), (0.70, 0.60, 0.86)),               # printed mounts: lilac
    (("battery",), (0.30, 0.69, 0.31)),                                 # battery: green
    (("servo", "flight", "gps", "radio", "pm", "rx", "airspeed", "esc"), (0.10, 0.47, 0.62)),  # electronics
    (("isolator", "foot"), (0.35, 0.25, 0.22)),                         # rubber: brown
]
FASTENER = (0.85, 0.65, 0.13)


def color_of(name: str, kind: str):
    if kind == "fastener":
        return FASTENER
    for prefixes, rgb in PALETTE:
        if name.startswith(prefixes):
            return rgb
    return (0.55, 0.55, 0.55)
