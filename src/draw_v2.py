"""
Build the v2 assembly drawing (v2/v2_robert.dxf) from the original drawing:

  * starts from src/original_R2000.dxf (DXF export of Ansamblu_Stoian_Alin.dwg),
  * keeps the frame, title block, bill of materials and every other layer setting,
  * removes the two views (front elevation + plan section) and their dimensions/balloons,
  * redraws both views at 1:1 from design.get('v2') - the same parameters as the 3D model,
  * updates the technical-characteristics text block to the v2 calculation.

Dimensions are written to v2/v2_dims.json so they can be added as real associative DIMENSION
objects by finish_v2_dwg.ps1 (ZWCAD COM). With --dims-as-geometry they are drawn as plain
lines + text instead (no CAD needed).

    python draw_v2.py [--dims-as-geometry]
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import design  # noqa: E402

P = design.get('v2')
DX, EY, PY = design.SHEET_DX, design.SHEET_ELEV_Y, design.SHEET_PLAN_Y
DIMS_AS_GEOM = '--dims-as-geometry' in sys.argv


def E(X, Y):                     # front elevation -> sheet
    return (X + DX, Y + EY)


def PL(X, Z):                    # plan section -> sheet
    return (X + DX, PY - Z)


ENTS, DIMS = [], []


def line(a, b, lay='CONTUR'):
    ENTS.append(dict(t='LINE', a=a, b=b, lay=lay))


def pline(pts, closed=True, lay='CONTUR', bulges=None):
    ENTS.append(dict(t='LWPOLYLINE', pts=pts, closed=closed, lay=lay, bulges=bulges))


def circle(c, r, lay='CONTUR'):
    ENTS.append(dict(t='CIRCLE', c=c, r=r, lay=lay))


def arc(c, r, a0, a1, lay='CONTUR'):
    ENTS.append(dict(t='ARC', c=c, r=r, a0=a0, a1=a1, lay=lay))


def text(s, p, h=3.2, lay='TEXT', rot=0.0, center=False):
    ENTS.append(dict(t='TEXT', s=s, p=p, h=h, lay=lay, rot=rot, center=center))


def hatch(pts):
    ENTS.append(dict(t='HATCH', pts=pts, lay='HASURA'))


def rect(f, x0, y0, x1, y1, lay='CONTUR'):
    pline([f(x0, y0), f(x1, y0), f(x1, y1), f(x0, y1)], True, lay)


def dim(p1, p2, loc, angle, txt):
    """angle 0 = horizontal measurement, 90 = vertical (sheet coordinates)."""
    DIMS.append(dict(p1=p1, p2=p2, loc=loc, ang=angle, text=txt))


def axis_cross(c, r):
    line((c[0] - r, c[1]), (c[0] + r, c[1]), 'AXE')
    line((c[0], c[1] - r), (c[0], c[1] + r), 'AXE')


def balloon(target, label_pt, num, right=True):
    """leader with a dot on the part, elbow + tail, position number (original drawing style)."""
    circle(target, 0.57, 'SUBTIRE')
    tail = (label_pt[0] + (12.86 if right else -12.86), label_pt[1])
    line(target, label_pt, 'SUBTIRE')
    line(label_pt, tail, 'SUBTIRE')
    tx = min(label_pt[0], tail[0]) + 2.0
    text(str(num), (tx, label_pt[1] + 1.7), 4.571428571428572)


# ---------------------------------------------------------------------------------- shortcuts
X1, X2, YA, WX, FLX, FLZ = P['X1'], P['X2'], P['YA'], P['WX'], P['FLX'], P['FLZ']
BT, FLLO, FLUP, TOP = P['BASE_T'], P['FL_LO'], P['FL_UP'], P['TOP']
RP, RG = P['R_CAP_P'], P['R_CAP_G']
BP, BG = P['BRG_P'], P['BRG_G']
G1, G2 = P['G1'], P['G2']
BRG_IN, BF, CT = P['BRG_IN'], P['BOSS_FACE'], P['CAP_T']
dw1 = 2 * P['AW'] * P['Z1'] / (P['Z1'] + P['Z2'])
dw2 = 2 * P['AW'] * P['Z2'] / (P['Z1'] + P['Z2'])
SL = P['SLOPE']


def chord_x(cx, R, dy):
    return math.sqrt(max(R * R - dy * dy, 0.0))


# ================================================================================== ELEVATION
def elevation():
    f = E
    # base + walls
    rect(f, -FLX, 0, FLX, BT)
    line(f(-WX, BT), f(-WX, FLLO))
    line(f(WX, BT), f(WX, FLLO))
    # split flanges, interrupted by the bearing caps
    hp = chord_x(X1, RP, P['FL_T'])
    hg = chord_x(X2, RG, P['FL_T'])
    for y in (FLLO, FLUP):
        line(f(-FLX, y), f(X1 - hp, y))
        line(f(X1 + hp, y), f(X2 - hg, y))
        line(f(X2 + hg, y), f(FLX, y))
    line(f(-FLX, YA), f(X1 - RP, YA))
    line(f(X1 + RP, YA), f(X2 - RG, YA))
    line(f(X2 + RG, YA), f(FLX, YA))
    line(f(-FLX, FLLO), f(-FLX, FLUP))
    line(f(FLX, FLLO), f(FLX, FLUP))
    # bearing caps / bosses
    for B, R in ((BP, RP), (BG, RG)):
        circle(f(B['x'], YA), R)
        sz, s, k, L, pitch = B['screw']
        Rh = s / math.sqrt(3)
        for q in (45, 135, 225, 315):
            a = math.radians(q)
            c = (B['x'] + B['pcd'] * math.cos(a), YA + B['pcd'] * math.sin(a))
            pline([f(c[0] + Rh * math.cos(math.radians(60 * i)), c[1] + Rh * math.sin(math.radians(60 * i)))
                   for i in range(6)], True)
            circle(f(*c), 0.42 * s, 'SUBTIRE')
    # input shaft end Ø40 with key, seal ring
    circle(f(X1, YA), 20.0)
    circle(f(X1, YA), 31.0, 'SUBTIRE')
    KI = P['KEY_IN']
    ky = YA + 20.0 - KI['t1']
    rect(f, X1 - KI['b'] / 2, ky + KI['h'] - 3.0, X1 + KI['b'] / 2, ky + KI['h'])
    # rolling circles (dash-dot)
    circle(f(X1, YA), dw1 / 2, 'AXE')
    circle(f(X2, YA), dw2 / 2, 'AXE')
    # cover: left wall, inspection slope, R arc
    line(f(-WX, FLUP), f(-WX, P['PAD_L_TOP']))
    line(f(-WX, P['PAD_L_TOP']), f(P['PAD_L_X1'], P['PAD_L_TOP']))
    line(f(*SL['A']), f(*SL['S']))
    a_lo = math.degrees(math.asin(P['FL_T'] / P['R_OUT']))
    arc(f(X2, YA), P['R_OUT'], a_lo, P['ARC_A0'])
    # right lifting pedestal
    for x in P['PAD_R']:
        y_arc = YA + chord_x(X2, P['R_OUT'], x - X2)
        line(f(x, y_arc), f(x, P['PAD_R_TOP']))
    line(f(P['PAD_R'][0], P['PAD_R_TOP']), f(P['PAD_R'][1], P['PAD_R_TOP']))
    # eye bolts
    for (x, ycol) in (P['EYE_L'], P['EYE_R']):
        rect(f, x - 15.7, ycol, x + 15.7, ycol + 8.57)
        c = (x, ycol + 25.71)
        circle(f(*c), 20.0)
        circle(f(*c), 10.71)
        line(f(x - 24.3, c[1]), f(x + 24.3, c[1]), 'AXE')
        line(f(x, ycol - 5.4), f(x, c[1] + 24.3), 'AXE')
    # inspection cover, gasket, screws, breather
    D, N = SL['D'], SL['N']

    def sp(s, n):
        return f(SL['A'][0] + D[0] * s + N[0] * n, SL['A'][1] + D[1] * s + N[1] * n)
    s0, s1 = P['VIZ_S0'], P['VIZ_S1']
    pline([sp(s0, 0), sp(s1, 0), sp(s1, 5.0), sp(s0, 5.0)])
    pline([sp(s0, 5.8), sp(s1, 5.8), sp(s1, 12.86), sp(s0, 12.86)])
    line(sp(s0, 5.4), sp(s1, 5.4), 'SUBTIRE')
    for sc in P['VIZ_SCREWS']:
        pline([sp(sc - 5.77, 12.86), sp(sc + 5.77, 12.86), sp(sc + 5.77, 16.86), sp(sc - 5.77, 16.86)])
    sb = P['BREATHER_S']
    pline([sp(sb - 10.97, 12.86), sp(sb + 10.97, 12.86), sp(sb + 10.97, 31.43), sp(sb - 10.97, 31.43)])
    line(sp(sb - 5.48, 12.86), sp(sb - 5.48, 31.43), 'SUBTIRE')
    line(sp(sb + 5.48, 12.86), sp(sb + 5.48, 31.43), 'SUBTIRE')
    pline([sp(sb - 17.15, 31.43), sp(sb + 17.15, 31.43), sp(sb + 17.15, 36.43), sp(sb + 8.0, 41.43),
           sp(sb - 8.0, 41.43), sp(sb - 17.15, 36.43)])
    # ribs under / over the bosses
    for x, ytop in ((X1, YA - RP), (X2, YA - RG)):
        line(f(x - 5.715, BT), f(x - 5.715, ytop))
        line(f(x + 5.715, BT), f(x + 5.715, ytop))
    ytop = YA + chord_x(X2, P['R_OUT'], 5.715)
    line(f(X2 - 5.715, YA + RG), f(X2 - 5.715, ytop))
    line(f(X2 + 5.715, YA + RG), f(X2 + 5.715, ytop))
    # ventilation louvre grilles at both ends: frame + slats
    for x0, x1 in ((-WX + 11.43, -WX + 30.0), (WX - 31.43, WX - 11.43)):
        y0, y1 = 35.71 - 4.0, 35.71 + 7.143 * 9 + 4.0
        rect(f, x0 - 2.2, y0 - 2.2, x1 + 2.2, y1 + 2.2)
        rect(f, x0, y0, x1, y1, 'SUBTIRE')
        for k in range(10):
            yk = 35.71 + 7.143 * k
            rect(f, x0, yk - 1.2, x1, yk + 1.2, 'SUBTIRE')
    # oil sight gauge (left) and drain plug (right)
    g0, g1, w0, w1 = P['GAUGE']
    rect(f, -WX - 20.0, g0, -WX, g1)
    rect(f, -WX - 16.0, w0, -WX - 4.0, w1, 'SUBTIRE')
    line(f(-WX - 18.0, P['OIL']), f(-WX - 2.0, P['OIL']), 'SUBTIRE')
    yd = 47.14
    rect(f, WX, yd - 12.86, WX + 11.43, yd + 12.86)
    rect(f, WX + 11.43, yd - 13.0, WX + 12.93, yd + 13.0)
    rect(f, WX + 12.93, yd - 9.81, WX + 22.93, yd + 9.81)
    line(f(WX + 12.93, yd - 4.9), f(WX + 22.93, yd - 4.9), 'SUBTIRE')
    line(f(WX + 12.93, yd + 4.9), f(WX + 22.93, yd + 4.9), 'SUBTIRE')
    # joint bolts seen from the front (one per column)
    ac = 18.0 / math.cos(math.radians(30))
    for x in sorted(set(round(b[0], 3) for b in P['FLANGE_BOLTS'])):
        rect(f, x - 12.0, FLUP - 1.0, x + 12.0, FLUP + 1.5)
        rect(f, x - ac / 2, FLUP + 1.5, x + ac / 2, FLUP + 9.0)
        line(f(x - ac / 4, FLUP + 1.5), f(x - ac / 4, FLUP + 9.0), 'SUBTIRE')
        line(f(x + ac / 4, FLUP + 1.5), f(x + ac / 4, FLUP + 9.0), 'SUBTIRE')
        rect(f, x - 12.0, FLLO - 1.5, x + 12.0, FLLO + 1.0)
        rect(f, x - ac / 2, FLLO - 12.3, x + ac / 2, FLLO - 1.5)
        line(f(x - ac / 4, FLLO - 12.3), f(x - ac / 4, FLLO - 1.5), 'SUBTIRE')
        line(f(x + ac / 4, FLLO - 12.3), f(x + ac / 4, FLLO - 1.5), 'SUBTIRE')
        tip = FLUP + 1.5 - 55.0
        rect(f, x - 6.0, tip, x + 6.0, FLLO - 12.3)
    # centre lines
    line(f(-FLX - 25, YA), f(FLX + 25, YA), 'AXE')
    line(f(X1, BT - 12), f(X1, P['PAD_L_TOP'] + 70), 'AXE')
    line(f(X2, BT - 12), f(X2, TOP + 15), 'AXE')
    # dimensions
    dim(f(FLX, 0), f(X2, TOP), (f(FLX + 30, 0)[0], f(0, TOP / 2)[1]), 90, f'{TOP:.0f}')
    dim(f(-FLX, 0), f(X1, YA), (f(-FLX - 30, 0)[0], f(0, YA / 2)[1]), 90, f'{YA:.0f}')
    # balloons
    balloon(sp(sb, 41.43), (sp(sb, 41.43)[0] - 10, f(0, TOP + 22)[1]), 18)
    balloon(f(X2 + 0.55 * P['R_OUT'], YA + 0.83 * P['R_OUT']), (f(X2 + 40, 0)[0], f(0, TOP + 22)[1]), 2)
    xb = P['FLANGE_BOLTS'][0][0]
    balloon(f(xb, FLUP + 5), (f(-FLX - 75, 0)[0], f(0, FLUP + 30)[1]), 17, right=False)
    balloon(f(-WX, YA - 70), (f(-FLX - 75, 0)[0], f(0, YA - 55)[1]), 1, right=False)


# ================================================================================== PLAN SECTION
def bearing_section(B, s):
    """tapered roller bearing in section (same construction as the 3D model)."""
    d, Dd, Tt = B['d'], B['D'], B['T']
    phi, dl = math.radians(12.0), math.radians(2.2)
    Bw, Cw = 0.93 * Tt, 0.81 * Tt
    rc, rw, L, ac = (d + Dd) / 4, 0.215 * (Dd - d) / 2, 0.62 * Tt, 0.52 * Tt
    rl, rs = rw + L / 2 * math.tan(dl), rw - L / 2 * math.tan(dl)
    u, nn = (math.cos(phi), -math.sin(phi)), (math.sin(phi), math.cos(phi))
    Pl = (ac - u[0] * L / 2, rc - u[1] * L / 2)
    Ps = (ac + u[0] * L / 2, rc + u[1] * L / 2)

    def lin(p, q):
        return lambda a: p[1] + (q[1] - p[1]) * (a - p[0]) / (q[0] - p[0])
    rcup = lin((Pl[0] + nn[0] * rl, Pl[1] + nn[1] * rl), (Ps[0] + nn[0] * rs, Ps[1] + nn[1] * rs))
    rkon = lin((Pl[0] - nn[0] * rl, Pl[1] - nn[1] * rl), (Ps[0] - nn[0] * rs, Ps[1] - nn[1] * rs))
    aF = Tt - Cw
    arib = Pl[0] - nn[0] * rl - 0.25
    rt = rkon(arib) + 0.9 * rl
    cup = [(Dd / 2, aF), (Dd / 2, Tt), (rcup(Tt), Tt), (rcup(aF), aF)]
    cone = [(d / 2, 0), (d / 2, Bw), (rkon(Bw), Bw), (rkon(arib), arib), (rt, arib), (rt, 0)]
    roller = [(Pl[0] - nn[0] * rl, Pl[1] - nn[1] * rl), (Pl[0] + nn[0] * rl, Pl[1] + nn[1] * rl),
              (Ps[0] + nn[0] * rs, Ps[1] + nn[1] * rs), (Ps[0] - nn[0] * rs, Ps[1] - nn[1] * rs)]
    for side in (-1, 1):
        def m(a, r):
            return PL(B['x'] + side * r, s * (BRG_IN + a))
        pline([m(0, d / 2), m(0, Dd / 2), m(Tt, Dd / 2), m(Tt, d / 2)])
        pline([m(a, r) for r, a in cup], True, 'SUBTIRE')
        pline([m(a, r) for r, a in cone], True, 'SUBTIRE')
        pline([m(a, r) for a, r in roller], True, 'SUBTIRE')
        line(m(Pl[0] - u[0] * 1.5, Pl[1] - u[1] * 1.5), m(Ps[0] + u[0] * 1.5, Ps[1] + u[1] * 1.5), 'AXE')


def cap_profile(B, thru, seal):
    R, Rsp = B['R'], B['D'] / 2 - 0.04
    dep = BF - (BRG_IN + B['T'])
    rin = 36.0 if B is BP else 48.0
    if thru:
        rh, rp = seal[0] / 2 + 1.0, seal[1] / 2
        return [(rh, 0.0), (rh, CT - 8.0), (rp, CT - 8.0), (rp, CT - 0.8), (rp + 0.8, CT), (R - 1.0, CT), (R, CT - 1.0),
                (R, 0.0), (Rsp, 0.0), (Rsp, -dep + 0.8), (Rsp - 0.8, -dep), (rin, -dep), (rin, 0.0)]
    return [(0, 4.0), (rin - 2, 4.0), (rin, 2.0), (rin, -dep), (Rsp - 0.8, -dep), (Rsp, -dep + 0.8), (Rsp, 0.0),
            (R, 0.0), (R, CT - 1.0), (R - 1.0, CT), (14.0, CT), (12.0, CT + 1.2), (0, CT + 1.2)]


def plan():
    f = PL
    # flange outline, body, cavity
    pts = design_rrect(-FLX, FLX, -FLZ, FLZ, P['FLR'])
    pline([f(x, z) for x, z in pts])
    line(f(-WX, -FLZ), f(-WX, FLZ))
    line(f(WX, -FLZ), f(WX, FLZ))
    cav = design_rrect(-P['IX'], P['IX'], -BRG_IN, BRG_IN, 5.71)
    pline([f(x, z) for x, z in cav])
    # joint bolt holes
    for (x, z) in P['FLANGE_BOLTS']:
        circle(f(x, z), 6.75)
        circle(f(x, z), 12.57, 'SUBTIRE')
        axis_cross(f(x, z), 15.7)
    # ---- pinion shaft (not sectioned)
    zo = BRG_IN + BP['T']
    rect(f, X1 - 20.0, zo, X1 + 20.0, P['IN_END'])
    KI = P['KEY_IN']
    slot(f, X1, KI['zc'], KI['L'], KI['b'])
    for s in (1, -1):
        rect(f, X1 - P['SHOULDER_IN_R'], s * P['B1'] / 2, X1 + P['SHOULDER_IN_R'], s * BRG_IN)
    rect(f, X1 - G1['ra'], -P['B1'] / 2, X1 + G1['ra'], P['B1'] / 2)
    for sx in (-1, 1):
        line(f(X1 + sx * dw1 / 2, -P['B1'] / 2), f(X1 + sx * dw1 / 2, P['B1'] / 2), 'AXE')
    tb = math.tan(P['BETA'])
    for dx in (-2.0, 2.0):
        line(f(X1 + dx - 0.5 * (P['B1'] - 8) * tb, -P['B1'] / 2 + 4), f(X1 + dx + 0.5 * (P['B1'] - 8) * tb, P['B1'] / 2 - 4),
             'SUBTIRE')
    # ---- output shaft, spacers, gear (sectioned) and keys
    zf = BRG_IN + BG['T'] - 1.0
    rect(f, X2 - 28.57, P['OUT_STEP'], X2 + 28.57, zf)
    rect(f, X2 - 25.0, P['OUT_END'], X2 + 25.0, P['OUT_STEP'])
    KO, KG = P['KEY_OUT'], P['KEY_GEAR']
    slot(f, X2, KO['zc'], KO['L'], KO['b'])
    slot(f, X2, 0.0, KG['L'], KG['b'], 'SUBTIRE')
    for s in (1, -1):
        rect(f, X2 - P['SPACER_R'], s * P['B2'] / 2, X2 + P['SPACER_R'], s * BRG_IN)
    h, w, ri, rf, ra = P['B2'] / 2, P['WEB_HALF'], P['RIM_IN'], G2['rf'], G2['ra']
    half = [(28.57, -h), (P['HUB_R'], -h), (P['HUB_R'], -w), (ri, -w), (ri, -h), (rf, -h), (rf, h), (ri, h), (ri, w),
            (P['HUB_R'], w), (P['HUB_R'], h), (28.57, h)]
    for sx in (-1, 1):
        poly = [f(X2 + sx * r, z) for r, z in half]
        pline(poly)
        hatch(poly)
        rect(f, X2 + sx * rf, -h, X2 + sx * ra, h)
        line(f(X2 + sx * dw2 / 2, -h), f(X2 + sx * dw2 / 2, h), 'AXE')
    # ---- bearings
    for B in (BP, BG):
        for s in (1, -1):
            bearing_section(B, s)
    # ---- caps (sectioned), seals, cap screws
    for B, s, thru, seal in ((BP, 1, True, (40, 62, 8)), (BP, -1, False, None), (BG, 1, False, None),
                             (BG, -1, True, (50, 72, 8))):
        prof = cap_profile(B, thru, seal)

        def m(r, a, sx=1):
            return f(B['x'] + sx * r, s * (BF + a))
        if thru:
            for sx in (-1, 1):
                poly = [m(r, a, sx) for r, a in prof]
                pline(poly)
                hatch(poly)
                ri_, ro_ = seal[0] / 2, seal[1] / 2
                q = [m(ri_, CT - seal[2], sx), m(ro_, CT - seal[2], sx), m(ro_, CT, sx), m(ri_, CT, sx)]
                pline(q)
                line(q[0], q[2], 'SUBTIRE')
        else:
            right = [m(r, a) for r, a in prof]
            left = [m(r, a, -1) for r, a in reversed(prof) if r > 0]
            poly = right + left
            pline(poly)
            hatch(poly)
        sz, sf, k, L, pitch = B['screw']
        wi, wo, wt = B['wash']
        acs = sf / math.cos(math.radians(30))
        a0 = BF + CT
        for sx in (-1, 1):
            x = B['x'] + sx * B['pcd'] * math.cos(math.radians(45))
            pline([f(x - wo / 2, s * a0), f(x + wo / 2, s * a0), f(x + wo / 2, s * (a0 + wt)), f(x - wo / 2, s * (a0 + wt))])
            pline([f(x - acs / 2, s * (a0 + wt)), f(x + acs / 2, s * (a0 + wt)), f(x + acs / 2, s * (a0 + wt + k)),
                   f(x - acs / 2, s * (a0 + wt + k))])
            line(f(x - acs / 4, s * (a0 + wt)), f(x - acs / 4, s * (a0 + wt + k)), 'SUBTIRE')
            line(f(x + acs / 4, s * (a0 + wt)), f(x + acs / 4, s * (a0 + wt + k)), 'SUBTIRE')
    # ---- centre lines
    line(f(-FLX - 25, 0), f(FLX + 25, 0), 'AXE')
    line(f(X1, P['IN_END'] + 12), f(X1, -BF - CT - 25), 'AXE')
    line(f(X2, BF + CT + 25), f(X2, P['OUT_END'] - 12), 'AXE')
    # ---- dimensions
    za = P['IN_END'] + 14
    dim(f(X1, P['IN_END'] + 6), f(X2, BF + CT + 18), (0, f(0, za + 12)[1]), 0, f'aw = {P["AW"]:.0f}')
    dim(f(-FLX, -FLZ), f(FLX, -FLZ), (0, f(0, -FLZ - CT - 30)[1]), 0, f'{2 * FLX:.0f}')
    dim(f(X1, P['IN_END']), f(X2, P['OUT_END']), (f(-FLX - 32, 0)[0], 0), 90, f'{P["IN_END"] - P["OUT_END"]:.0f}')
    dim(f(X1 - 20, P['IN_END'] - 10), f(X1 + 20, P['IN_END'] - 10), (0, f(0, P['IN_END'] + 4)[1]), 0, '%%C40k6')
    dim(f(X2 - 25, P['OUT_END'] + 10), f(X2 + 25, P['OUT_END'] + 10), (0, f(0, P['OUT_END'] - 4)[1]), 0, '%%C50k6')
    dim(f(X1 - 20, BF + CT), f(X1 - 20, P['IN_END']), (f(X1 - 42, 0)[0], 0), 90, f'{P["IN_END_L"]:.0f}')
    dim(f(X2 + 25, P['OUT_STEP']), f(X2 + 25, P['OUT_END']), (f(X2 + 47, 0)[0], 0), 90, f'{P["OUT_END_L"]:.0f}')
    dim(f(-FLX, -FLZ), f(-FLX, FLZ), (f(-FLX - 14, 0)[0], 0), 90, f'{2 * FLZ:.0f}')
    # ---- balloons (back row above, front rows below, like the original)
    yb = f(0, -(BF + CT) - 38)[1]
    yf = f(0, BF + CT + 38)[1]
    xs = sorted([X1 - 70, X1 - 12, X1 + 30, X2 - 25, X2 + 8, X2 + 60, X2 + 110])
    back = [((X1 - 0.6 * RP, -(BF + 0.5 * CT)), 6), ((X1 + 0.6 * (BP['D'] / 2), -(BRG_IN + 0.6 * BP['T'])), 10),
            ((X2 - 0.55 * (BG['D'] / 2), -(BRG_IN + 0.6 * BG['T'])), 11), ((X2 - 32.0, -(BF + CT - 3)), 13),
            ((X2 + 0.62 * RG, -(BF + 0.5 * CT)), 9), ((X2 + 0.75 * G2['rf'], -0.5 * P['B2']), 5)]
    for (pt, n), xl in zip(back, xs[1:]):
        balloon(f(*pt), (f(xl, 0)[0], yb), n)
    front = [((X1 - 0.6 * RP, BF + 0.5 * CT), 7), ((X1 + 23.0, BF + CT - 3), 12), ((X2 - 0.6 * RG, BF + 0.5 * CT), 8),
             ((X2, 0.0), 15)]
    for (pt, n), xl in zip(front, (X1 - 80, X1 + 25, X2 - 40, X2 + 85)):
        balloon(f(*pt), (f(xl, 0)[0], yf), n)
    balloon(f(X1, KI['zc'] - 8), (f(X1 + 40, 0)[0], yf - 18), 14)
    balloon(f(X1 + 12, P['IN_END'] - 30), (f(X1 + 40, 0)[0], yf - 34), 3)
    balloon(f(X2, KO['zc']), (f(X2 - 70, 0)[0], f(0, KO['zc'] + 8)[1]), 16, right=False)
    balloon(f(X2 + 15, KO['zc'] - 25), (f(X2 - 70, 0)[0], f(0, KO['zc'] - 18)[1]), 4, right=False)


def slot(f, xc, zc, L, b, lay='SUBTIRE'):
    r = b / 2
    pts = [f(xc - r, zc - L / 2 + r), f(xc + r, zc - L / 2 + r), f(xc + r, zc + L / 2 - r), f(xc - r, zc + L / 2 - r)]
    # bulge +-1 on the rounded ends: the orientation flips because plan y = 218.18 - Z
    ENTS.append(dict(t='LWPOLYLINE', pts=pts, closed=True, lay=lay, bulges=[-1.0, 0.0, -1.0, 0.0]))


def design_rrect(x0, x1, z0, z1, r, seg=8):
    pts = []
    for cx, cz, a0 in ((x1 - r, z0 + r, -90), (x1 - r, z1 - r, 0), (x0 + r, z1 - r, 90), (x0 + r, z0 + r, 180)):
        for k in range(seg + 1):
            t = math.radians(a0 + 90 * k / seg)
            pts.append((cx + r * math.cos(t), cz + r * math.sin(t)))
    return pts


# ================================================================================== dims as geometry
def dims_to_geometry():
    for d in DIMS:
        (x1, y1), (x2, y2), (lx, ly) = d['p1'], d['p2'], d['loc']
        if d['ang'] == 0:
            a, b = (x1, ly), (x2, ly)
            line((x1, y1), (x1, ly + math.copysign(2, ly - y1)), 'COTE')
            line((x2, y2), (x2, ly + math.copysign(2, ly - y2)), 'COTE')
            mid, rot = ((x1 + x2) / 2, ly + 1.2), 0.0
        else:
            a, b = (lx, y1), (lx, y2)
            line((x1, y1), (lx + math.copysign(2, lx - x1), y1), 'COTE')
            line((x2, y2), (lx + math.copysign(2, lx - x2), y2), 'COTE')
            mid, rot = (lx - 1.2, (y1 + y2) / 2), 90.0
        line(a, b, 'COTE')
        for p, q in ((a, b), (b, a)):
            L = math.dist(p, q) or 1
            ux, uy = (q[0] - p[0]) / L, (q[1] - p[1]) / L
            pline([p, (p[0] + 2.5 * ux - 0.45 * uy, p[1] + 2.5 * uy + 0.45 * ux),
                   (p[0] + 2.5 * ux + 0.45 * uy, p[1] + 2.5 * uy - 0.45 * ux)], True, 'COTE')
        text(d['text'].replace('%%C', 'Ø'), mid, 2.5, 'COTE', rot, center=True)


# ================================================================================== DXF writing
def read_pairs(path):
    with open(path, 'r', encoding='cp1252', errors='replace') as fh:
        lines = fh.read().splitlines()
    return [(lines[i].strip(), lines[i + 1]) for i in range(0, len(lines) - 1, 2)]


def g(code, val):
    return (str(code), val if isinstance(val, str) else repr(float(val)) if isinstance(val, float) else str(val))


class Writer:
    def __init__(self, seed):
        self.h = seed

    def handle(self):
        self.h += 1
        return format(self.h, 'X')

    def head(self, typ, lay, sub):
        return [g(0, typ), g(5, self.handle()), g(330, '1F'), g(100, 'AcDbEntity'), g(8, lay), g(100, sub)]

    def ent(self, e):
        t = e['t']
        if t == 'LINE':
            return self.head('LINE', e['lay'], 'AcDbLine') + [g(10, e['a'][0]), g(20, e['a'][1]), g(30, 0.0),
                                                           g(11, e['b'][0]), g(21, e['b'][1]), g(31, 0.0)]
        if t == 'CIRCLE':
            return self.head('CIRCLE', e['lay'], 'AcDbCircle') + [g(10, e['c'][0]), g(20, e['c'][1]), g(30, 0.0), g(40, e['r'])]
        if t == 'ARC':
            return self.head('ARC', e['lay'], 'AcDbCircle') + [g(10, e['c'][0]), g(20, e['c'][1]), g(30, 0.0), g(40, e['r']),
                                                             g(100, 'AcDbArc'), g(50, float(e['a0'])), g(51, float(e['a1']))]
        if t == 'LWPOLYLINE':
            out = self.head('LWPOLYLINE', e['lay'], 'AcDbPolyline') + [g(90, len(e['pts'])), g(70, 1 if e['closed'] else 0),
                                                                     g(43, 0.0)]
            for i, p in enumerate(e['pts']):
                out += [g(10, float(p[0])), g(20, float(p[1]))]
                if e.get('bulges') and e['bulges'][i]:
                    out.append(g(42, float(e['bulges'][i])))
            return out
        if t == 'TEXT':
            out = self.head('TEXT', e['lay'], 'AcDbText') + [g(10, e['p'][0]), g(20, e['p'][1]), g(30, 0.0), g(40, float(e['h'])),
                                                           g(1, e['s'])]
            if e['rot']:
                out.append(g(50, float(e['rot'])))
            if e['center']:
                out += [g(72, 1), g(11, e['p'][0]), g(21, e['p'][1]), g(31, 0.0)]
            return out + [g(100, 'AcDbText')]
        if t == 'HATCH':
            out = self.head('HATCH', e['lay'], 'AcDbHatch') + [g(10, 0.0), g(20, 0.0), g(30, 0.0), g(210, 0.0), g(220, 0.0),
                                                             g(230, 1.0), g(2, '_U'), g(70, 0), g(71, 0), g(91, 1), g(92, 3),
                                                             g(72, 0), g(73, 1), g(93, len(e['pts']))]
            for p in e['pts']:
                out += [g(10, float(p[0])), g(20, float(p[1]))]
            sp = 3.571428571428571
            return out + [g(97, 0), g(75, 1), g(76, 0), g(52, 45.0), g(41, sp), g(77, 0), g(78, 1), g(53, 45.0), g(43, 0.0),
                          g(44, 0.0), g(45, -sp * math.sqrt(0.5)), g(46, sp * math.sqrt(0.5)), g(79, 0), g(98, 0)]
        raise ValueError(t)


TECH = {
    'P = 22,5 kW ; u = 4,5': 'P = 11 kW ; u = 3,15 (ureal = 70/22 = 3,18)',
    'n1 = 1318 rot/min ; n2 = 307 rot/min': 'n1 = 458 rot/min ; n2 = 145 rot/min',
    'T1 = 247,5 Nm ; T2 = 1113,75 Nm ': 'T1 = 229,2 Nm ; T2 = 721,35 Nm',
    'aw = 160 mm ; Rulmenti: 30206, 30208': 'aw = 140 mm ; Rulmenti: 30206, 30208',
}


def build_dxf(src, dst):
    pairs = read_pairs(src)
    # section boundaries
    i_ent = next(i for i, p in enumerate(pairs) if p == ('2', 'ENTITIES'))
    i_end = next(i for i in range(i_ent, len(pairs)) if pairs[i] == ('0', 'ENDSEC'))
    body = pairs[i_ent + 1:i_end]
    ents, cur = [], None
    for p in body:
        if p[0] == '0':
            cur = [p]
            ents.append(cur)
        else:
            cur.append(p)
    kept, removed = [], 0
    for e in ents:
        typ = e[0][1]
        lay = next((v for c, v in e if c == '8'), '')
        paper = any(c == '67' and v.strip() == '1' for c, v in e)
        xs = [float(v) for c, v in e if c in ('10', '11', '13', '14')]
        in_views = (typ != 'VIEWPORT' and not paper and lay != 'CHENAR' and xs
                    and any(200.0 <= x <= 990.0 for x in xs) and max(xs) < 990.0)
        if in_views:
            removed += 1
            continue
        if typ == 'TEXT':
            for k, (c, v) in enumerate(e):
                if c == '1' and v in TECH:
                    e[k] = ('1', TECH[v])
        kept.append(e)
    seed_i = next(i for i, p in enumerate(pairs) if p == ('9', '$HANDSEED'))
    seed = int(pairs[seed_i + 1][1], 16)
    w = Writer(seed + 0x100)
    new = [w.ent(e) for e in ENTS]
    # extra tech-data line under the original block (same style as its lines)
    new.append(w.ent(dict(t='TEXT', s='z1 = 22 ; z2 = 70 ; mn = 3 mm ; beta = 10%%d ; xn1 = +0,24 ; xn2 = -0,2842',
                          p=(35.0, 36.0), h=3.2, lay='TEXT', rot=0, center=False)))
    new.append(w.ent(dict(t='TEXT', s='b1 = 44 mm ; b2 = 42 mm ; da1 = 74,46 ; da2 = 217,54 ; df1 = 60,96 ; df2 = 204,04',
                          p=(35.0, 28.0), h=3.2, lay='TEXT', rot=0, center=False)))
    pairs[seed_i + 1] = ('5', format(w.h + 0x100, 'X'))
    out = pairs[:i_ent + 1] + [p for e in kept for p in e] + [p for e in new for p in e] + pairs[i_end:]
    with open(dst, 'w', encoding='cp1252', newline='\r\n') as fh:
        for c, v in out:
            fh.write(f'{c:>3}\n{v}\n')
    return removed, len(new)


def lisp_str(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"') + '"'


def lisp_ent(e):
    """entmake list for one entity (AutoCAD core console, no ActiveX)."""
    L = lambda c, v: f'(cons {c} {v})'
    pt = lambda c, p: f'(list {c} {p[0]:.6f} {p[1]:.6f} 0.0)'
    lay = L(8, lisp_str(e['lay']))
    t = e['t']
    if t == 'LINE':
        return f"(list '(0 . \"LINE\") {lay} {pt(10, e['a'])} {pt(11, e['b'])})"
    if t == 'CIRCLE':
        return f"(list '(0 . \"CIRCLE\") {lay} {pt(10, e['c'])} (cons 40 {e['r']:.6f}))"
    if t == 'ARC':
        return (f"(list '(0 . \"ARC\") {lay} {pt(10, e['c'])} (cons 40 {e['r']:.6f}) "
                f"(cons 50 {math.radians(e['a0']):.9f}) (cons 51 {math.radians(e['a1']):.9f}))")
    if t == 'LWPOLYLINE':
        s = (f"(list '(0 . \"LWPOLYLINE\") '(100 . \"AcDbEntity\") {lay} '(100 . \"AcDbPolyline\") "
             f"(cons 90 {len(e['pts'])}) (cons 70 {1 if e['closed'] else 0})")
        for i, p in enumerate(e['pts']):
            s += f" (list 10 {p[0]:.6f} {p[1]:.6f})"
            if e.get('bulges') and e['bulges'][i]:
                s += f" (cons 42 {e['bulges'][i]:.6f})"
        return s + ')'
    if t == 'TEXT':
        s = f"(list '(0 . \"TEXT\") {lay} {pt(10, e['p'])} (cons 40 {e['h']:.6f}) (cons 1 {lisp_str(e['s'])})"
        if e['rot']:
            s += f" (cons 50 {math.radians(e['rot']):.9f})"
        if e['center']:
            s += f" '(72 . 1) {pt(11, e['p'])}"
        return s + ')'
    if t == 'HATCH':
        sp = 3.571428571428571
        s = ("(list '(0 . \"HATCH\") '(100 . \"AcDbEntity\") '(8 . \"HASURA\") '(100 . \"AcDbHatch\") "
             "'(10 0.0 0.0 0.0) '(210 0.0 0.0 1.0) '(2 . \"_U\") '(70 . 0) '(71 . 0) '(91 . 1) '(92 . 3) "
             f"'(72 . 0) '(73 . 1) (cons 93 {len(e['pts'])})")
        for p in e['pts']:
            s += f" (list 10 {p[0]:.6f} {p[1]:.6f})"
        return s + (f" '(97 . 0) '(75 . 1) '(76 . 0) '(52 . 45.0) (cons 41 {sp}) '(77 . 0) '(78 . 1) '(53 . 45.0) "
                    f"'(43 . 0.0) '(44 . 0.0) (cons 45 {-sp * math.sqrt(0.5)}) (cons 46 {sp * math.sqrt(0.5)}) '(79 . 0) '(98 . 0))")
    raise ValueError(t)


EXTRA_TECH = [('z1 = 22 ; z2 = 70 ; mn = 3 mm ; beta = 10%%d ; xn1 = +0,24 ; xn2 = -0,2842', (35.0, 36.0)),
              ('b1 = 44 mm ; b2 = 42 mm ; da1 = 74,46 ; da2 = 217,54 ; df1 = 60,96 ; df2 = 204,04', (35.0, 28.0))]


def write_lisp(path):
    """AutoLISP that turns a copy of the original DWG into v2 (run by acad core console)."""
    out = [';; generated by src/draw_v2.py - turns a copy of Ansamblu_Stoian_Alin.dwg into the v2 drawing',
           '(defun rc:xs (ed / r) (foreach g ed (if (member (car g) (list 10 11 13 14)) (setq r (cons (cadr g) r)))) r)',
           '(defun rc:inrange (xs / ok) (foreach x xs (if (and (>= x 200.0) (<= x 990.0)) (setq ok T))) ok)',
           '(defun rc:erase-views ( / ss i e ed xs n lay typ)',
           '  (setq ss (ssget "_X" (list (cons 410 "Model"))) i 0 n 0)',
           '  (if ss (repeat (sslength ss)',
           '    (setq e (ssname ss i) ed (entget e) i (1+ i) lay (cdr (assoc 8 ed)) typ (cdr (assoc 0 ed)) xs (rc:xs ed))',
           '    (if (and xs (/= lay "CHENAR") (/= typ "VIEWPORT")',
           '             (rc:inrange xs) (< (apply (function max) xs) 990.0))',
           '      (progn (entdel e) (setq n (1+ n))))))',
           '  (princ (strcat "\\nRC: erased " (itoa n) " view entities")) n)',
           '(defun rc:tech ( / ss i e ed s new pairs)',
           '  (setq pairs (list ' + ' '.join(f'(cons {lisp_str(k)} {lisp_str(v)})' for k, v in TECH.items()) + '))',
           '  (setq ss (ssget "_X" (list (cons 0 "TEXT") (cons 410 "Model"))) i 0)',
           '  (if ss (repeat (sslength ss)',
           '    (setq e (ssname ss i) ed (entget e) i (1+ i) s (cdr (assoc 1 ed)) new (cdr (assoc s pairs)))',
           '    (if new (entmod (subst (cons 1 new) (assoc 1 ed) ed)))',
           '    (if (member s (list ' + ' '.join(lisp_str(t) for t, _ in EXTRA_TECH) + ')) (entdel e)))))',
           '(defun rc:ents ( / n)', '  (setq n 0)']
    for e in ENTS:
        out.append(f'  (if (entmake {lisp_ent(e)}) (setq n (1+ n)))')
    for s, p in EXTRA_TECH:
        out.append(f'  (entmake {lisp_ent(dict(t="TEXT", s=s, p=p, h=3.2, lay="TEXT", rot=0, center=False))})')
    out.append('  (princ (strcat "\\nRC: created " (itoa n) " entities")) n)')
    out.append('(defun rc:dims ( / )')
    out.append('  (setvar "CLAYER" "COTE")')
    for d in DIMS:
        p1, p2, loc = d['p1'], d['p2'], d['loc']
        if d['ang'] == 0:
            lp = ((p1[0] + p2[0]) / 2, loc[1])
            hv = '"_H"'
        else:
            lp = (loc[0], (p1[1] + p2[1]) / 2)
            hv = '"_V"'
        out.append(f'  (command "_.DIMLINEAR" (list {p1[0]:.6f} {p1[1]:.6f}) (list {p2[0]:.6f} {p2[1]:.6f}) {hv} "_T" '
                   f'{lisp_str(d["text"])} (list {lp[0]:.6f} {lp[1]:.6f}))')
    out.append('  (setvar "CLAYER" "0") (princ))')
    out.append('(defun rc:build ( / os)')
    out.append('  (setq os (getvar "OSMODE")) (setvar "OSMODE" 0) (setvar "CMDECHO" 0)')
    out.append('  (rc:erase-views) (rc:tech) (rc:ents) (rc:dims)')
    out.append('  (setvar "OSMODE" os) (princ "\\nRC: v2 build done") (princ))')
    with open(path, 'w', encoding='ascii', newline='\r\n') as fh:
        fh.write('\n'.join(out) + '\n')


if __name__ == '__main__':
    elevation()
    plan()
    write_lisp(os.path.join(ROOT, 'v2', 'build_v2.lsp'))
    if DIMS_AS_GEOM:
        dims_to_geometry()
    os.makedirs(os.path.join(ROOT, 'v2'), exist_ok=True)
    src = os.path.join(HERE, 'original_R2000.dxf')
    dst = os.path.join(ROOT, 'v2', 'v2_robert.dxf')
    removed, added = build_dxf(src, dst) if os.path.exists(src) else (0, len(ENTS))
    with open(os.path.join(ROOT, 'v2', 'v2_dims.json'), 'w') as fh:
        json.dump(DIMS, fh, indent=1)
    print(f'removed {removed} view entities, added {added}; {len(DIMS)} dimensions -> v2_dims.json; {dst}')
