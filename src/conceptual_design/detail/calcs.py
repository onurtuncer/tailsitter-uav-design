"""
detail/calcs.py -- limit loads, member checks and every bolted joint (ADR-0021).

Hand-calculation methods, one row per check.  A row passes when
    margin = allowable / (required factor x applied) - 1 >= 0.
Units N, mm, MPa.  Moments N.mm.
"""
from __future__ import annotations

import math
from typing import Dict, List

from .analysis import cg, inertia
from .cad import DetailModel, box, rot
from .check import Check
from .power import mission
from .stand import uncapped
from .trim import cruise_trim
from .vanes import cruise_exit, vane_moment


def tube_I(od, idd):
    return math.pi / 64 * (od ** 4 - idd ** 4)


def landing(m: DetailModel, M: float) -> Dict[str, float]:
    """Elastic touchdown on `legs_active` legs: strut overhang + leg bending."""
    c, L, q = m.c, m.c["loads"], m.c["tail"]
    E = c["materials"]["CFRP"]["E"]
    a = m.hull.r(q["x_strut"][0]) - 4            # mid-boss support radius
    rp, rf = q["leg_root"][0] - 2, q["leg_foot"][0]
    Is, Il = tube_I(*q["d_strut"]), tube_I(8, 6)
    th = math.atan2(rf - rp, q["leg_foot"][1] - q["leg_root"][1])
    lf = m.leg_len - 26
    f = (((rf - a) ** 2 * a + ((rf - a) ** 3 - (rf - rp) ** 3) / 3) / (E * Is)
         + math.sin(th) ** 2 * lf ** 3 / (3 * E * Il))
    k = L["legs_active"] / f                     # N/mm
    W = M * L["g"]
    F = W + math.sqrt(W * W + k * M * L["v_sink"] ** 2 * 1000)
    P = F / L["legs_active"]
    return dict(k=k, F=F, P=P, n=F / W, stroke=F / k, a=a, rp=rp, rf=rf, th=th, lf=lf,
                M_wall=P * (rf - a), M_pod=P * (rf - rp), M_leg=P * math.sin(th) * lf)


def tipover(m: DetailModel, M, cg_st) -> Dict[str, float]:
    L, q, w = m.c["loads"], m.c["tail"], m.c["wing"]
    h = q["leg_foot"][1] - cg_st
    r = q["leg_foot"][0] * math.cos(math.pi / 4)
    S = w["chord"] * w["span"] * 1e-6
    hw = q["leg_foot"][1] - (m.x_le + 0.5 * w["chord"])
    V = math.sqrt(M * L["g"] * r / (0.5 * L["rho"] * L["Cd_plate"] * S * hw))
    r0 = 0.113 * math.cos(math.pi / 4) * 1000    # former legs on the duct
    return dict(angle=math.degrees(math.atan2(r, h)), V_tip=V, V_old=V * math.sqrt(r0 / r), h=h, r=r)


def pod_section(m: DetailModel, st: float):
    """Section modulus [mm3] of one pod + tributary skin about its tangential axis."""
    s = m.parts["duct"].solid
    slab = box(st, st + 0.5, -9, 9, 100, 135)
    sec = rot(s, -45).intersect(slab).val()
    A = sec.Volume() / 0.5
    zc = sec.Center().z
    bb = sec.BoundingBox()
    mm = sec.matrixOfInertia(sec)
    I_y = (mm[1][1]) / 0.5 - A * 0.5 ** 2 / 12     # about y through the centroid
    return A, I_y / max(bb.zmax - zc, zc - bb.zmin)


def joint_table(m: DetailModel):
    """Preload and tightening torque of every joint, limited by the softest part."""
    S, mats = m.c["fasteners"], m.c["materials"]
    rows = {}
    for f in m.fasteners:
        s = S[f.size]
        names = list(f.clear)
        plastics = [n for n in names if m.parts[n].material in ("PETG", "PA-CF", "LW-ASA")]
        A = math.pi / 4 * (s["head_d"] ** 2 - s["clear"] ** 2)
        T = s["T_thru"] if f.anchor == "nut" else s["T_ins"]
        if plastics:
            # creep limit under head: PETG 20 MPa, foamed ASA at its bearing allowable
            foam = any(m.parts[n].material == "LW-ASA" for n in plastics)
            T = min(T, s["d"] * S["K_nut"] * (mats["LW-ASA"]["bearing"] if foam else 20.0) * A / 1000)
        if f.anchor == "insert":
            knock = 0.35 / 2 if m.parts[f.into].material == "LW-ASA" else 0.7
            T = min(T, knock * s["F_pull"] * S["K_nut"] * s["d"] / 1000)
        if f.anchor == "tapped" and f.into.startswith("isolator"):
            T = min(T, 0.40)
        if f.into.startswith("servo_arm"):                   # thread cut in a thin nylon arm
            T = min(T, 0.02)
        if f.light:
            T = min(T, 0.45)
        F = T * 1000 / (S["K_nut"] * s["d"])
        r = rows.setdefault(f.joint, dict(n=0, size=f.size, L=set(), anchor=f.anchor, T=T, F=F,
                                          sigma=F / s["As"], light=f.light, into=set(), clear=set()))
        r["n"] += 1
        r["T"], r["F"] = min(r["T"], T), min(r["F"], F)
        r["sigma"] = r["F"] / s["As"]
        r["L"].add(f.L)
        def strip(n):
            return n.rstrip("0123456789_").replace("_L_", "_").replace("_R_", "_").removesuffix("_L").removesuffix("_R")
        r["clear"].update(strip(n) for n in names)
        if f.into:
            r["into"].add(strip(f.into))
    return dict(sorted(rows.items()))


def run_checks(m: DetailModel, tab) -> Dict[str, object]:
    c = m.c
    L, S, mat, q, w = c["loads"], c["fasteners"], c["materials"], c["tail"], c["wing"]
    M_g, (xcg, _, _) = cg(tab)
    M = M_g / 1000
    W = M * L["g"]
    U = L["sf_ult"]
    J = U * L["sf_fitting"]
    prop, land, tip = mission(c, M), landing(m, M), tipover(m, M, xcg)
    jt = joint_table(m)
    CF, PE, AL, LW = mat["CFRP"], mat["PETG"], mat["AL6060"], mat["LW-ASA"]
    out: List[Check] = []

    def add(*a):
        out.append(Check(*a))

    def bolt(joint, case, V=0.0, T=0.0, fac=J, bearing=(), insert=False, note=""):
        """Combined shear + external tension on one screw, plus bearing and pull-out."""
        r = jt[joint]
        s = S[r["size"]]
        Fp = (300.0 if r["light"] else S["proof"]) * s["As"]
        eq = math.sqrt((fac * T + r["F"]) ** 2 + (fac * V / S["shear_frac"]) ** 2)
        add("Joint", joint, case, f"screw: preload {r['F']:.0f} N + V {V:.1f} N, T {T:.1f} N per screw{note}",
            eq, Fp, "N", 1.0)
        for name, sig, t in bearing:
            if V > 0:
                add("Joint", joint, case, f"bearing in {name}, t = {t:g} mm", V / (s["d"] * t), sig, "MPa", fac)
        if insert:
            # torque already comes from the pull-out strength, so the useful question is whether the joint stays
            # closed once the plastic has crept to half the preload.  Shear goes through the screw and is in the bearing rows
            if T > 0:
                add("Joint", joint, case, "insert joint stays closed at half preload", T, 0.5 * r["F"], "N", fac)

    # ------------------------------------------------ members
    n = L["n_limit"]
    lift = n * W
    b2, yl = w["span"] / 2, c["frame"]["y_lon"]
    wy = lift / w["span"]                                    # N/mm, uniform (conservative outboard)
    I8 = tube_I(8, 6)
    M_sp = wy * (b2 - yl) ** 2 / 2
    add("Member", "Wing spar 8x6 CFRP", "LC1 2.5 g", "bending at saddle, M = w(b/2-y)^2/2",
        M_sp * 4 / I8, CF["s_comp"], "MPa", U)
    defl = wy * (b2 - yl) ** 4 / (8 * CF["E"] * I8)
    add("Member", "Wing spar 8x6 CFRP", "LC1 2.5 g", "tip deflection, spar alone, limit 12 % semi-span",
        defl, 0.12 * b2, "mm", 1.0)
    qd = 0.5 * L["rho"] * L["V_max"] ** 2 * 1e-6
    T_w = abs(L["Cm0"]) * qd * w["chord"] ** 2 * (b2 - yl)
    arm = (w["x_frac_pin"] - w["x_frac_spar"]) * w["chord"]
    ecc = lift / 2 * (w["x_frac_spar"] - w["x_ac_frac"]) * w["chord"]
    F_pin = (T_w + ecc) / arm
    add("Member", "Wing skin, foamed ASA", "LC6 35 m/s", "Bredt shear flow, single cell",
        T_w / (2 * 0.0822 * w["chord"] ** 2 * w["t_skin"]), LW["s_layer"] / 2, "MPa", U)
    b_d = w["rib_pitch"] / math.sqrt(2)             # side of a skin diamond, edges taken as hinged
    add("Member", "Wing skin, foamed ASA", "LC6 35 m/s", f"shear wrinkling of a {b_d:.0f} mm diamond",
        T_w / (2 * 0.0822 * w["chord"] ** 2 * w["t_skin"]),
        9.34 * math.pi ** 2 * LW["E"] / (12 * (1 - 0.35 ** 2)) * (w["t_skin"] / b_d) ** 2, "MPa", U)
    y1 = w["y_spar_end"]
    I_sk = 2 * w["chord"] * w["t_skin"] * 7.5 ** 2
    add("Member", "Wing skin outboard of spar", "LC1 2.5 g", "skin bending, spanwise = interlayer",
        wy * (b2 - y1) ** 2 / 2 * 10.6 / I_sk, LW["s_layer"], "MPa", U)
    add("Member", "Rear pin d4 steel", "LC1 + LC6", "bending over 3 mm saddle-to-plate gap",
        F_pin * 3 * 2 / tube_I(4, 0), mat["STEEL"]["s_y"], "MPa", U)
    add("Member", "Pin sleeve in wing root", "LC1 + LC6", "bearing over 34 mm",
        F_pin / (4 * 34), LW["bearing"], "MPa", U)

    # longerons: inertia of everything ahead of the spar, free body about the spar station
    Mfwd = sum(v[0] / 1000 * L["g"] * n * (m.x_spar - v[1][0]) for k, v in tab.items()
               if v[1][0] < m.x_spar and not k.startswith(("wing", "spar", "servo_a", "aileron")))
    Il = (8 ** 4 - 6 ** 4) / 12 - 2 * 3.3 * 1.0 * 3.5 ** 2
    add("Member", "Longerons 8x8x1, net section", "LC1 2.5 g", "two rails carry all bending, shell ignored",
        Mfwd / 2 * 4 / Il, AL["s_y"], "MPa", U)

    P = land["P"]
    Is = tube_I(*q["d_strut"])
    add("Member", "Strut rod d10 CFRP" if not q["d_strut"][1] else f"Strut tube {q['d_strut'][0]:.0f}x{q['d_strut'][1]:.0f} CFRP", "LC3 landing", f"bending at tailcone wall, P = {P:.0f} N per leg",
        land["M_wall"] * q["d_strut"][0] / 2 / Is, CF["s_comp"], "MPa", U)
    add("Member", "Leg tube 8x6 CFRP", "LC3 landing", "bending at socket mouth",
        land["M_leg"] * 4 / I8, CF["s_comp"], "MPa", U)
    e1 = 127 - 105.5
    add("Member", "Pod, strut socket", "LC3 landing", "couple bearing 6M/(d L^2)",
        6 * land["M_pod"] / (q["d_strut"][0] * e1 ** 2), PE["bearing"], "MPa", U)
    add("Member", "Pod, leg socket", "LC3 landing", "couple bearing 6M/(d L^2), L = 26",
        6 * land["M_leg"] / (8 * 26 ** 2), PE["bearing"], "MPa", U)
    A_pod, Z_pod = pod_section(m, m.hull.dx + 533.0)
    add("Member", f"Strut/leg block, station {m.hull.dx + 533:.0f}", "LC3 landing", f"bending across layers, Z = {Z_pod:.0f} mm3 (from CAD)",
        land["M_pod"] / Z_pod, PE["s_layer"], "MPa", U)
    add("Member", "Tailcone strut bosses", "LC3 landing", "bearing 2P over 12 mm boss",
        P / (q["d_strut"][0] * 12), PE["bearing"], "MPa", U)
    # tailcone shell: axial + side load at the narrowest net section (four cooling slots)
    R, t = m.hull.r(m.hull.dx + 476), c["hull"]["t_tail"]
    A_net = (2 * math.pi * R - 4 * 10) * t
    M_side = 0.3 * land["F"] * (q["leg_foot"][1] - m.hull.dx - 476)
    add("Member", "Tailcone shell, net at slots", "LC3 + 30 % side", "axial + bending across layers",
        land["F"] / A_net + M_side / (math.pi * R ** 2 * t * 0.85), PE["s_layer"], "MPa", U)
    # motor plate, edge supported on 4 screws: treated as simply supported disc, central ring load
    a_, b_ = q["r_plate_bolt"], c["cots"]["motor"]["pcd"] / 2
    s_pl = 3 * prop["T_max"] / (2 * math.pi * q["t_plate"] ** 2) * (1.33 * math.log(a_ / b_) + 1)
    add("Member", "Motor plate 2 mm 6061-T6", "LC4 max thrust", "simply supported disc, ring load, x2 for cut-outs",
        2 * s_pl, mat["AL6061"]["s_y"], "MPa", U)
    sv = c["cots"]["servo"]
    # vane shaft
    qj = prop["T_max"] / (math.pi * 0.1015 ** 2)              # upper bound jet dynamic pressure
    S_v = q["vane_chord"] * (q["vane_tip_r"] - 45.6) * 1e-6
    F_v = 1.2 * qj * S_v
    lev = (45.6 + q["vane_tip_r"]) / 2 - 38
    add("Member", "Vane shaft d4 steel", "LC4 vane stalled at max thrust", f"cantilever, F = {F_v:.2f} N",
        F_v * lev * 32 / (math.pi * q["vane_shaft_d"] ** 3), mat["STEEL"]["s_y"], "MPa", U)
    add("Member", "684ZZ outer bearing", "LC4 vane stalled at max thrust", "static radial load, C0 = 225 N",
        F_v * (lev + 13.5) / 13.5, 225.0, "N", U)
    hm = F_v * 0.25 * q["vane_chord"]
    add("Member", "Servo ES3352 at 4.8 V", "LC4 vane stalled at max thrust", "hinge moment, 1:1 linkage",
        hm, sv["T_4V8"] * 9.80665e-2, "N.mm", 2.5)
    add("Member", "Vane shaft in bearing web", "LC4", "bearing seat 9 x 4 in PETG",
        F_v * (lev + 13.5) / 13.5 / 36, PE["bearing"], "MPa", U)

    # ------------------------------------------------ joints
    g10 = L["crash_g_aft"]
    P_al, P_pe = AL["bearing"], PE["bearing"]
    bolt("J01 shell-longeron", "LC5 10 g on shell mass", V=0.09 * L["g"] * g10 / 10,
         bearing=(("PETG shell pad", P_pe, 1.5),))
    # longerons ahead of the spar as a cantilever; the shell is ignored
    xsp = m.x_spar
    M_f = sum(v[0] * (xsp - v[1][0]) for k, v in tab.items() if v[1][0] < xsp) / 1000 * L["g"] * n
    add("Member", "Longerons 8x8x1, forward body", "LC1 2.5 g", "two tubes, cantilever from the spar, shell ignored",
        M_f / (2 * (8 ** 4 - 6 ** 4) / 12 / 4), AL["s_y"], "MPa", U)
    bolt("J03 longeron-crossbeam", "LC5 10 g avionics", V=0.06 * L["g"] * g10 / 4,
         bearing=(("longeron wall", P_al, 2),))
    # tail joint: axial inertia of the forward body + side moment
    Ffwd = land["F"] * sum(v[0] for v in tab.values() if v[1][0] < c["hull"]["x_tail"]) / M_g
    side = 0.3 * land["F"] * (q["leg_foot"][1] - m.hull.dx - 402)
    V4 = math.hypot(Ffwd / 4 + side / (2 * 2 * yl) , side / (2 * 18) * 0.25)
    bolt("J04 tailcone-longeron", "LC3 + 30 % side", V=V4,
         bearing=(("PETG tongue", P_pe, c["frame"]["t_tongue"]), ("longeron wall", P_al, 2)))
    p_lid = 0.6 * qd * 107 * 260
    bolt("J06 lid-longeron", "LC6 suction on lid", T=p_lid / 6, note=" (6 retention points)")
    bolt("J07 cold plate", "LC5 10 g ESC", V=0.045 * L["g"] * g10 / 4, bearing=(("PETG shell", P_pe, 1.5),))
    fcm = (c["cots"]["fc"]["mass"] + c["cots"]["gps"]["mass"] + 18) / 1000 * L["g"]
    bolt("J09 FC isolator", "LC5 10 g", V=fcm * g10 / 4)
    add("Joint", "J09 FC isolator", "LC5 10 g", "bobbin shear, rated 15 N [E]", fcm * g10 / 4, 15.0, "N", U)
    bolt("J10 GPS bridge", "LC5 10 g", V=0.04 * L["g"] * g10 / 4, insert=True, bearing=(("PETG tray", P_pe, 2),))
    eqp = sum(c["cots"][k]["mass"] for k in ("radio", "pm", "ubec", "airspeed", "rx"))
    m_cr = (c["cots"]["battery"]["mass"] + tab["battery_tray"][0] + eqp + 10) / 1000       # with straps and tape
    n_cr = 2 * len(c["frame"]["x_cradle_screw"])
    h_cr = c["frame"]["z_battery"] - c["cots"]["battery"]["dims"][2] / 2                    # pack centre from the longeron axis
    bolt("J11 cradle-longeron", "LC5 10 g battery", V=m_cr * L["g"] * g10 / n_cr,
         T=m_cr * L["g"] * g10 * abs(h_cr) / 126 / 2, bearing=(("PETG cradle lug", P_pe, 2.5),))
    bolt("J11 cradle-longeron", "LC1 2.5 g", T=m_cr * L["g"] * n / n_cr, note=", pack hangs on the lugs")
    add("Joint", "J11 cradle-longeron", "LC1 2.5 g", "lug bending, 14 wide, 2.5 thick, 17 mm from wall to screw, gussets ignored",
        m_cr * L["g"] * n / n_cr * 17.2 * 6 / (14 * 2.5 ** 2), PE["s_plane"], "MPa", J)
    zc_ = (c["frame"]["z_battery"] + 2.1 - 4) / 2
    I_w = 2 * 2.0 * (2 * zc_) ** 3 / 12                                                    # two side walls, floor ignored
    add("Joint", "Battery cradle", "LC1 2.5 g", "side walls bending between end lugs, 126 mm, floor ignored",
        m_cr * L["g"] * n * 126 / 8 * zc_ / I_w, PE["s_plane"], "MPa", U)
    q_dome = 0.5 * L["rho"] * L["V_max"] ** 2 * math.pi * (c["nose"]["dome_d"] / 2000) ** 2
    m_dome = sum(tab[k][0] for k in ("nose_dome", "nose_ring")) / 1000
    bolt("J27 nose ring", "LC5 10 g + dome drag at 35 m/s", V=(q_dome + m_dome * L["g"] * g10) / 4,
         T=2 * m_dome * L["g"] * g10 * 25 / 90, insert=True, bearing=(("PETG shell", P_pe, 1.0),))
    cm = c["camera"]
    m_tilt = sum(tab[k][0] for k in ("camera_module", "camera_cradle", "tilt_lever")) + 2.0      # g, with screws
    m_unit = sum(tab[k][0] for k in m.camera_parts) + 6.0
    W_u, W_t = m_unit / 1000 * L["g"] * g10, m_tilt / 1000 * L["g"] * g10
    bolt("J29 camera unit", "LC5 10 g", V=W_u / 4, T=W_u * 15 / (2 * 49), insert=True, bearing=(("PETG frame", P_pe, 2.5),))
    bolt("J30 camera board", "LC5 10 g", V=W_t / 4, T=W_t / 4, insert=True)
    bolt("J31 tilt pivot", "LC5 10 g", V=W_t / 2, insert=True, bearing=(("PETG frame", P_pe, 2.5),))
    bolt("J32 camera servo strap", "LC5 10 g", T=c["cots"]["servo"]["mass"] / 1000 * L["g"] * g10 / 2, insert=True)
    bolt("J33 camera computer", "LC5 10 g", V=cm["computer"]["mass"] / 1000 * L["g"] * g10 / 4,
         T=cm["computer"]["mass"] / 1000 * L["g"] * g10 / 4, insert=True)
    add("Joint", "Camera tilt servo", "LC5 10 g", "camera held 8 mm off the pivot, half of 4.8 V torque",
        W_t * 8 / 1000, 0.5 * c["cots"]["servo"]["T_4V8"] * 9.80665e-5, "N m", J)
    # pivot arm: 2.5 mm web 12 mm deep at mid length plus a 3 x 5.5 mm rib, cantilever from the frame plate
    A1, A2 = 12 * 2.5, 3 * 5.5
    yb = (A1 * 1.25 + A2 * 5.25) / (A1 + A2)
    I_a = 12 * 2.5 ** 3 / 12 + A1 * (yb - 1.25) ** 2 + 3 * 5.5 ** 3 / 12 + A2 * (5.25 - yb) ** 2
    k_a = 2 * 3 * mat["PETG"]["E"] * I_a / (c["nose"]["x_lip"] - cm["x_pivot"]) ** 3
    rps = prop["rpm_hover"] / 60
    add("Member", "Camera pivot arms", "Vibration", "sideways mode above 1/rev in hover, frame plate taken as rigid",
        rps, math.sqrt(k_a * 1000 / (m_tilt / 1000)) / 2 / math.pi, "Hz", 1.15)
    bolt("J28 pitot mast", "20 N knock on the tube", V=10.0, T=20 * (c["pitot"]["z"] - m.hull.R) / 17, insert=True)
    W_b, b_st = c["cots"]["battery"]["mass"] / 1000 * L["g"] * g10, c["cots"]["battery"]["dims"][1]
    add("Joint", "Battery forward stop", "LC5 10 g battery", "2.5 mm wall, load 8 mm above the floor",
        W_b * 8 * 6 / ((b_st + 4.6) * 2.5 ** 2), PE["s_plane"], "MPa", J)
    add("Joint", "Battery aft stop", "LC5 10 g battery", "2.5 mm wall, load 8 mm above the floor",
        W_b * 8 * 6 / ((b_st + 4.6) * 2.5 ** 2), PE["s_plane"], "MPa", J)
    bolt("J38 arming socket", "40 N pull on the plug", T=20.0)
    bolt("J12 wing retention", "Handling 40 N pull", V=40.0,
         bearing=(("longeron wall", P_al, 1),), insert=True)
    add("Joint", "J12 wing retention", "Handling 40 N pull", "tab shear-out behind the insert",
        40.0 / (2 * 8.85 * 2.2), PE["s_layer"], "MPa", J)
    add("Joint", "J12 wing retention", "Handling 40 N pull", "glue shear round the root plate, foamed ASA governs",
        40.0 / (2 * 160 * w["root_plate"][1]), LW["s_layer"] / 2, "MPa", U)
    # the tab sits 0.15 mm under the longeron and the spar has 0.2 mm of play: the tab may take the whole root load
    add("Joint", "J12 wing retention", "LC1 2.5 g", "tab bending if it meets the longeron before the spar seats",
        lift / 2 * 9.5 * 6 / (12 * 7.2 ** 2), PE["s_layer"], "MPa", J)
    R_sp = lift / 2
    bolt("J13 spar saddle", "Inverted -1.25 g", T=R_sp / 2 / 2)
    add("Joint", "J13 spar saddle", "LC1 2.5 g", "spar bearing on saddle, 10 mm",
        R_sp / (8 * 10), PE["bearing"], "MPa", J)
    add("Joint", "J13 spar saddle", "Inverted -1.25 g", "3 mm strap bending between screws, 24 mm",
        R_sp / 2 * 24 / 4 * 6 / (10 * 3.0 ** 2), PE["s_plane"], "MPa", J)
    bolt("J14 pin saddle", "LC1 + LC6", T=F_pin / 2)
    Qm, om = prop["Q_max"], prop["rpm_max"] * math.pi / 30
    F_im = L["imbalance_gmm"] * 1e-6 * om ** 2
    r15 = c["cots"]["motor"]["pcd"] / 2
    bolt("J15 motor-plate", "LC4 torque + imbalance", V=Qm / (4 * r15) + F_im / 2, T=F_im * 25 / (2 * r15) / 2)
    bolt("J16 plate-tailcone", "LC4 torque + imbalance", V=Qm / (4 * q["r_plate_bolt"]) + F_im / 2,
         T=F_im * 28 / (2 * 34), insert=True)
    # prop nut
    ad = c["cots"]["adapter"]
    F5 = ad["T_nut"] * 1000 / (S["K_nut"] * ad["d_thread"])
    add("Joint", "J25 prop nut M6", "LC4 max torque", "friction drive, 2 faces, mu 0.2, r 5; 50 % preload loss",
        Qm, 0.5 * F5 * 0.2 * 5.0 * 2, "N.mm", U)
    add("Joint", "J25 prop nut M6", "Assembly", "hub compression, glass-nylon",
        F5 / (math.pi / 4 * (12 ** 2 - 6.4 ** 2)), 60.0, "MPa", 1.5)
    bolt("J17 strut clamp", "LC3 landing", T=0.0)
    bolt("J18 leg pin", "Handling 60 N pull", V=30.0, bearing=(("CFRP tube wall", CF["bearing"], 1),))
    aft = sum(v[0] for k, v in tab.items() if k.startswith(("centerbody", "servo_vane", "servo_strap", "tail_fair",
              "vane", "bearing", "stator", "J20", "J21", "J22", "J23")) or k.startswith("servo_horn")) / 1000
    m.m_aft = aft
    bolt("J19 stator pin", "LC3 landing", V=aft * L["g"] * land["n"] / 4, bearing=(("CFRP tube wall", CF["bearing"], 1),))
    P_st, l_st, L_so = aft * L["g"] * land["n"] / 4, q["r_duct_in"] - c["hull"]["r_end"], c["hull"]["r_end"] - q["r_stator_in"]
    add("Member", "Stator tube socket", "LC3 landing", "couple bearing 6M/(d L^2), tube fixed both ends",
        6 * P_st * l_st / 2 / (q["d_stator"][0] * L_so ** 2), P_pe, "MPa", J)
    bolt("J20 centerbody-stator", "LC4 four vanes", V=4 * F_v / 4 + aft * L["g"] * n / 4,
         insert=True, bearing=(("PETG boss", P_pe, 5),))
    m_c = sum(v[0] for k, v in tab.items() if k.startswith(("vane", "servo_vane", "servo_strap", "servo_horn", "bearing",
                                                                   "tail_fair", "J22", "J23", "J26"))) / 1000
    bolt("J21 cartridge-centerbody", "LC5 10 g + two vanes", V=m_c * L["g"] * g10 / 4 + 2 * F_v / 4,
         T=m_c * L["g"] * g10 / 4 + 2 * F_v * 9 / (2 * 48.4), insert=True, bearing=(("PETG spider", P_pe, 2.6),))
    add("Joint", "Servo in its pocket", "LC5 10 g toward the axis", "0.13 mm transfer tape on two 23 x 9 mm sides, shear",
        sv["mass"] / 1000 * L["g"] * g10 / (2 * 23 * 9), 0.05, "MPa", 2.5)
    bolt("J22 servo strap", "LC5 10 g + horn load", T=sv["mass"] / 1000 * L["g"] * g10 / 2 + hm / 10 / 2, insert=True)
    bolt("J23 vane root", "LC4 vane stalled", V=F_v * lev / 5.0 / 2, bearing=(("vane sheet", mat["AL6061"]["bearing"], 1.5),))
    bolt("J24 servo cover", "LC5 10 g", T=(sv["mass"] + 5) / 1000 * L["g"] * g10 / 4, insert=True)

    # ------------------------------------------------ control surfaces
    S_a = w["aileron_span"] * w["aileron_chord"] * 1e-6
    q_max = 0.5 * L["rho"] * L["V_max"] ** 2
    F_a = 1.2 * q_max * S_a
    hm_a = F_a * 0.40 * w["aileron_chord"]
    g, k = w["drive"], m.ail_kin
    case = "LC6 fully stalled aileron"
    T_s = hm_a * math.tan(k["bend"])                         # largest at neutral, where the shaft has least leverage
    arm_b = 0.6 * g["L_bent"] * math.cos(k["bend"])          # centre of contact in the slot, aft of the hinge
    F_b = hm_a / arm_b
    d3 = math.pi * g["d"] ** 3
    add("Control", "Aileron servo ES3352 at 4.8 V", case, "shaft torque, bent-shaft drive",
        T_s, sv["T_4V8"] * 9.80665e-2, "N.mm", 2.5)
    add("Control", "Aileron drive shaft d2", case, "bending at the 30 deg bend with torsion",
        math.hypot(F_b * 0.6 * g["L_bent"] * 32 / d3, math.sqrt(3) * T_s * 16 / d3), mat["STEEL"]["s_y"], "MPa", U)
    add("Control", "Aileron drive shaft d2", case, "twist between coupler and hinge, limit 1 deg",
        math.degrees(T_s * k["L"] / (77000 * d3 * g["d"] / 32)), 1.0, "deg", 1.0)
    add("Control", "Aileron slot liner, brass", case, "bearing of the shaft over half its bent length",
        F_b / (g["d"] * g["L_bent"] / 2), mat["BRASS"]["bearing"], "MPa", J)
    add("Control", "Aileron slot, PETG", case, "0.6 mm wall over the liner, 6 mm wide plate pushed at its middle",
        F_b * 6.0 / 8 * 6 / (4.5 * 0.6 ** 2), PE["s_layer"], "MPa", J)
    add("Control", "Aileron hinge pin d2", case, "double shear, all load on one of three lugs",
        (F_a + F_b) / (2 * d3 / g["d"] / 4), 0.58 * mat["STEEL"]["s_y"], "MPa", U)
    add("Control", "Aileron hinge lug, PETG", case, "net section 2 x 1.4 x 4 mm, all load on one lug",
        (F_a + F_b) / (2 * 1.4 * 4), PE["s_layer"], "MPa", J)
    add("Joint", "Hinge beam in the wing", case, "glue shear on two 60 x 5 mm faces, foamed ASA governs",
        (F_a + F_b) / (2 * 60 * 5), LW["s_layer"] / 2, "MPa", U)
    bolt("J35 aileron coupler", case, V=T_s / (2 * 5.7), bearing=(("servo arm, nylon", 30.0, 1.8),))
    F_35 = jt["J35 aileron coupler"]["F"]
    add("Joint", "J35 aileron coupler", "Assembly", "thread shear in the 1.8 mm servo arm",
        F_35 / (0.5 * math.pi * 2 * 1.8), 25.0, "MPa", 1.25)
    F_36 = 0.05 * 1000 / (0.2 * 2)                           # M2 set screw at 0.05 N.m into its brass insert
    add("Joint", "J36 shaft set screw M2x4", case, "torque held by a 1.2 mm wide flat, screw seated on it",
        T_s, F_36 * 0.6, "N.mm", 2.5)
    add("Joint", "J36 shaft set screw M2x4", "Assembly", "insert pull-out from the coupler", F_36, S["M2"]["F_pull"], "N", 1.25)
    E_st = mat["STEEL"]["E"]
    bolt_T = 0.6                                             # N.m, M3x3 socket set screw into aluminium
    F_ax = bolt_T * 1000 / (0.2 * 3)
    add("Joint", "J26 set screws M3x3", "LC4 vane stalled at max thrust", "lever slip torque on the round shaft, mu 0.15, r 2",
        hm, F_ax * 0.15 * 2.0, "N.mm", 2.5)
    add("Joint", "J26 set screws M3x3", "LC5 10 g along shaft", "axial slip of vane, clamp and shaft in the lever, mu 0.15",
        0.016 * L["g"] * g10, F_ax * 0.15, "N", 2.5)
    ro = mat[q["vane_root_mat"]]
    wf = math.sqrt((q["vane_shaft_d"] / 2) ** 2 - (q["vane_shaft_d"] / 2 - .6) ** 2)
    add("Joint", "Vane clamp on shaft flats", "LC4 vane stalled at max thrust", "bearing on two flats 0.6 deep, 3.8 long, screws loose",
        1.5 * hm / (wf ** 2 * 3.8), ro["bearing"], "MPa", J)
    add("Member", "Vane clamp, printed", "LC4 vane stalled at max thrust", "bending above the block, 11 x 8.4 split section",
        F_v * lev * 6 / (11 * 8.4 ** 2 / 4), ro["s_layer"], "MPa", U)
    R_in = F_v * lev / 13.5
    I_sh = math.pi / 64 * q["vane_shaft_d"] ** 4
    P_b = max(R_in, F_v * (lev + 13.5) / 13.5)
    add("Control", "684ZZ inner bearing", "LC4 vane stalled at max thrust", "static radial load, C0 = 225 N", R_in, 225.0, "N", U)
    add("Control", "684ZZ rating life", "LC4 held continuously", "L10 oscillating +/-20 deg at 2 Hz, C = 640 N; hours needed / available",
        500.0, (640.0 / P_b) ** 3 * 1e6 / (2 * 3600 * 80 / 360), "h", 1.0)
    add("Control", "Vane tip deflection", "LC4 vane stalled at max thrust", "shaft d4 cantilever from the outer bearing",
        F_v * lev ** 2 * (lev + 13.5) / (3 * E_st * I_sh), 0.5, "mm", 1.0)
    T_stall = sv["T_6V"] * 9.80665e-2
    F_stop = T_stall / 6.5
    add("Control", "Hard stop columns", "Servo stalls against the stop", "shear of a printed 2.1 x 1.6 column, two faces",
        F_stop / (2 * 2.1 * 1.6), 0.6 * PE["s_layer"], "MPa", 1.0)
    m_v = sum(tab[k][0] for k in ("vane_T", "vane_root_a_T", "vane_root_b_T")) / 1000
    z_v = sum(tab[k][0] * tab[k][1][2] for k in ("vane_T", "vane_root_a_T", "vane_root_b_T")) / 1000 / m_v - 36
    f_vb = math.sqrt(3 * E_st * I_sh / (z_v ** 2 * (z_v + 13.5)) * 1000 / m_v) / (2 * math.pi)
    add("Control", "Vane bending mode over shaft speed", "LC4", "shaft d4, 1/rev at maximum speed x 1.2 separation",
        prop["rpm_max"] / 60, f_vb, "Hz", 1.2)

    # hover control: is there enough moment, and does the propeller reaction vanish?
    vp = dict(n=4, chord=q["vane_chord"] / 1000, r_root=0.0471, r_tip=q["vane_tip_r"] / 1000,
              ar_eff_factor=L["vane_ar_factor"], cl_max=L["vane_cl_max"])
    ex = m.exit_design
    lo20, lo10, mid, ten, full = (vane_moment(ex, vp, math.radians(d) * L["vane_delta_max"] / 20)
                                  for d in (-20, -10, 0, 10, 20))
    add("Control", "Propeller reaction in hover", "All four vanes at full travel",
        "propeller torque against the most the vanes can hold", ex.Q, full["M"], "N·m", 1.0)
    pair10, pair20 = ten["F"] - lo10["F"], full["F"] - lo20["F"]      # opposite vanes, no roll moment held
    arm_c = (q["x_vane_hinge"] - xcg) / 1000
    S_w = w["chord"] * w["span"] * 1e-6
    a_w = 0.5 * L["rho"] * L["Cd_plate"] * S_w * (m.x_le + .5 * w["chord"] - xcg) / 1000
    wind = []
    for arm_i in L["inlet_arm_range"]:                       # M = a V^2 + m_dot arm V
        b_ = ex.mdot * arm_i
        wind.append((-b_ + math.sqrt(b_ ** 2 + 4 * a_w * pair20 * arm_c)) / (2 * a_w))
    hover = dict(V=ex.V, q=ex.q, swirl=[math.degrees(ex.swirl(r / 1000)) for r in (40.6, 73.0, 104.5)], Q=ex.Q,
                 vane_roll=full["M"], short=ex.Q - full["M"], roll0=mid["M"], roll10=ten["M"] - mid["M"],
                 F0=mid["F"], F20=full["F"], pitch10=pair10 * arm_c, pitch20=pair20 * arm_c, slope=ten["slope"],
                 wind=sorted(wind), f_vane=f_vb,
                 play=math.degrees(2 * 0.04 / 10))

    # ------------------------------------------------ the aircraft as a whole
    p, cr, e = c["power"], c["cruise"], c["power"]["ubec"]
    W_g = M * L["g"]
    add("System", "Thrust-to-weight, full battery", "Hover", "bench table and pack model, duct gain not counted", p["TW_min"], prop["TW"], "-", 1.0)
    add("System", "Thrust-to-weight, landing", "Hover", f"same, pack at {100 * prop['soc_land']:.0f} % after the mission",
        p["TW_min"], prop["TW_land"], "-", 1.0)
    add("System", "Battery energy", "Mission", "hover, cruise and avionics, with 20 % left after landing",
        prop["E_used"], (1 - p["battery"]["soc_min"]) * prop["E_nom"], "Wh", 1.0)
    add("System", "Battery temperature", "Mission, 40 °C day", "pack heated by its own resistance; rise against allowed rise",
        prop["T_batt"] - p["battery"]["T_amb"], p["battery"]["T_max"] - p["battery"]["T_amb"], "K", 1.0)
    rat = p["motor_rating"]
    add("System", "Motor heat, power", "Hover", "against the maker's continuous rating", prop["P_hover"], rat["P"], "W", 1.0)
    add("System", "Motor heat, time", "Hover", f"{prop['I_motor']:.0f} A in the motor; the maker's {rat['I']:.0f} A for {rat['t']:.0f} s holds the same heat",
        cr["t_leg"], rat["t"] * (rat["I"] / prop["I_motor"]) ** 2, "s", 1.0)
    add("System", "Motor speed", "Full battery, throttle capped", f"against no-load speed on the {rat['cells']} cells the maker allows",
        prop["rpm_max"], rat["cells"] * 4.2 * p["motor"]["KV"], "rpm", 1.0)
    add("System", "Speed controller current", f"Full battery, throttle capped at {uncapped(c)['share']*100:.0f} %", "battery side", prop["I_max"], p["motor"]["I_esc"], "A", 1.0)
    add("System", "5 V servo supply", "All seven servos stalled", "servo stall current 1.2 A assumed, plus camera computer",
        7 * e["I_servo"] + e["I_computer"], e["I_peak"], "A", 1.0)
    V_s = math.sqrt(2 * W_g / (L["rho"] * S_w * w["CL_max"]))
    add("System", "Stall speed", "Level flight", f"stall at {V_s:.1f} m/s; cruise is at least 1.3 times faster", cr["V_stall_ratio"] * V_s, cr["V"], "m/s", 1.0)
    tr = cruise_trim(c, m.hull, m.x_le, xcg, W_g)
    T_cr = W_g / cr["LD"]
    exc = cruise_exit(cr["V"], T_cr, 0.08, L["rho"], c["hull"]["r_end"] / 1000, q["r_duct_in"] / 1000)
    vane_cr = (vane_moment(exc, vp, math.radians(L["vane_delta_max"]))["F"]
               - vane_moment(exc, vp, math.radians(-L["vane_delta_max"]))["F"]) * (q["x_vane_hinge"] - xcg) / 1000
    add("System", "Cruise trim", f"Level flight at {cr['V']:g} m/s", "pitching moment of wing, duct and hull against half the vane moment",
        abs(tr["M"]), cr["trim_share"] * vane_cr, "N·m", 1.0)
    add("System", "Static margin", "Cruise", "wing, duct and hull; at least 5 % of chord", 0.05, max(1e-6, tr["static_margin"]), "-", 1.0)
    zcg = cg(tab)[1][2] / 1000
    add("System", "CG off the thrust line", "Hover", "moment against a fifth of the vane pitch moment", abs(zcg) * W_g, 0.2 * hover["pitch20"], "N·m", 1.0)
    add("System", "Crosswind in hover", "Steady wind", "target speed against the lower estimate of what the vanes hold",
        L["wind_design"], hover["wind"][0], "m/s", 1.0)
    trim = dict(tr, vane=vane_cr, V_stall=V_s, z_cg=zcg * 1000)

    # ------------------------------------------------ vibration
    f1 = prop["rpm_hover"] / 60
    E = CF["E"]
    l_s = q["r_duct_in"] - (c["hull"]["r_end"] - 2)
    k_lo, k_hi = 4 * 3 * E * tube_I(*q["d_stator"]) / l_s ** 3, 4 * 12 * E * tube_I(*q["d_stator"]) / l_s ** 3
    f_cb = [math.sqrt(k * 1000 / aft) / (2 * math.pi) for k in (k_lo, k_hi)]
    aft2 = sum(v[0] for k, v in tab.items() if v[1][0] > m.hull.dx + 545 and not k.startswith(("motor", "prop", "J15", "J16"))) / 1000
    l_t = 105.5 - m.hull.r(q["x_strut"][0])
    f_du = [math.sqrt(4 * a * E * Is / l_t ** 3 * 1000 / aft2) / (2 * math.pi) for a in (3, 12)]
    m_fc = fcm / L["g"]
    fn = 56.0
    vib = dict(f_1rev=f1, f_1rev_max=prop["rpm_max"] / 60, f_3rev=3 * f1, f_centerbody=f_cb, f_duct=f_du,
               k_fc=m_fc * (2 * math.pi * fn) ** 2 / 4 / 1000,
               Tr=math.sqrt((1 + (0.2 * f1 / fn) ** 2) / ((1 - (f1 / fn) ** 2) ** 2 + (0.2 * f1 / fn) ** 2)),
               m_aft=aft, F_imbalance=F_im)
    I_cg = inertia(m, tab)
    arm_v = (q["x_vane_hinge"] - xcg) / 1000
    ctl = dict(I=I_cg, arm=arm_v, ddot_pitch=math.degrees(hover["pitch10"] / I_cg[1]),
               ddot_yaw=math.degrees(hover["pitch10"] / I_cg[2]), ddot_roll=math.degrees(hover["roll10"] / I_cg[0]))
    return dict(trim=trim, hover=hover, F_aileron=F_a, M=M, cg=xcg, checks=out, joints=jt, prop=prop, land=land, tip=tip, vib=vib, ctl=ctl,
                spar_defl=defl, F_pin=F_pin, F_vane=F_v)
