"""
Shared design parameters for the RC-00 reducer, one set per version.

  v1 - the original assembly drawing Ansamblu_Stoian_Alin.dwg (aw = 160, gearing from its spec block)
  v2 - the project calculation in v2/ (handwritten pages + projectroberts.pdf):
       P = 11 kW, n1 = 458 rpm, T1 = 229,2 N.m, u = 3,15 (real 70/22 = 3,18), aw = 140 mm,
       mn = 3, z1/z2 = 22/70, beta = 10 deg, xn1 = +0,24, xn2 = -0,2842, b1/b2 = 44/42,
       da1/da2 = 74,46/217,54, df1/df2 = 60,96/204,04  (corrected values from the PDF review).
       Shafts, bearings, caps, seals and keys stay as in the original drawing (the PDF: "raman cele din
       proiectul tau"), the housing is resized around the smaller gear pair.

Model coordinates (mm): X along the line of centres, Y up from the base underside, Z toward the observer of
the front elevation.  Drawing coordinates of the A0 sheet: x = X + 521.48, y_elev = Y + 454.61,
y_plan = 218.18 - Z  (same sheet placement as the original drawing).
"""
import math

SHEET_DX, SHEET_ELEV_Y, SHEET_PLAN_Y = 521.48, 454.61, 218.18


def _gear(z, mn, beta, xn):
    an = math.radians(20)
    mt = mn / math.cos(beta)
    at = math.atan(math.tan(an) / math.cos(beta))
    d = z * mt
    return dict(z=z, mn=mn, beta=beta, xn=xn, d=d, db=d * math.cos(at), at=at, mt=mt)


def get(version='v1'):
    P = dict(version=version)
    # ---- parts that are common to both versions (original drawing) ----
    P.update(BASE_T=28.57, FLOOR=40.0, FLR=17.14, CAP_T=17.14, FL_T=17.14, WALL=9.0,
             BRG_P=dict(name='Rulment 30206', pos='10', d=42.86, D=88.57, T=24.64, pcd=52.86,
                        screw=(8, 13.0, 5.3, 25.0, 1.25), tap=3.4, hole=4.5, wash=(8.4, 16.0, 1.6)),
             BRG_G=dict(name='Rulment 30208', pos='11', d=57.14, D=114.29, T=28.21, pcd=67.14,
                        screw=(10, 16.0, 6.4, 30.0, 1.5), tap=4.25, hole=5.5, wash=(10.5, 20.0, 2.0)),
             IN_END_L=82.57, OUT_END_L=110.03, SEAT_IN_R=21.43, SHOULDER_IN_R=25.71, SEAT_OUT_R=28.57,
             SPACER_R=35.71, HUB_R=48.57)
    if version == 'v1':
        mn, z1, z2 = 2.5, 23, 103
        beta = math.acos(mn * (z1 + z2) / (2 * 160.0))
        P.update(
            AW=160.0, X1=-121.43, X2=38.57, YA=206.43, MN=mn, Z1=z1, Z2=z2, BETA=beta, XN1=0.0, XN2=0.0,
            B1=68.57, B2=64.28, WX=185.0, WZ=52.0, IZ=42.0, FLX=222.14, FLZ=82.5, BRG_IN=48.57,
            R_CAP_P=65.71, R_CAP_G=80.0, R_OUT=146.43, ARC_A0=125.0, LEFT_TOP=275.0,
            OIL=102.86, GAUGE=(71.43, 134.29, 80.0, 125.71), PAD_R_TOP=306.43, PLATE_L=88.57, PLATE_HZ=35.0,
            WIN_HZ=22.0, SCREW_Z=25.0,
            FLANGE_BOLTS=[(sx * 203.57, z) for sx in (-1, 1) for z in (62.5, 0.0, -62.5)],
            BLOCK=dict(x0=-61.43, x1=-35.71, h=40.0, bolts=[(-48.57, 65.71), (-48.57, -65.71)]),
            FOUND_HOLES=[(sx * 203.57, sz * 45.0) for sx in (-1, 1) for sz in (-1, 1)],
            WEB_HALF=11.43, RIM_IN=119.5, HOLE_R=84.0, HOLE_r=18.0,
            KEY_IN=dict(b=8.0, h=7.0, t1=4.0, L=40.0, zc=140.0),
            KEY_GEAR=dict(b=12.0, h=8.0, t1=5.0, L=56.0),
            KEY_OUT=dict(b=14.0, h=9.0, t1=5.5, L=70.0, zc=-145.0),
            NAMEPLATE=(100.0, 156.0, 113.0, 147.0),
            PLATE_TXT=[('REDUCTOR CILINDRIC', 3.3), ('RC-00   P = 22,5 kW', 2.6), ('u = 4,5     aw = 160 mm', 2.6),
                       ('n1 = 1318  n2 = 307 rot/min', 2.35), ('T2 = 1113,75 Nm', 2.35)],
            SPEC=dict(P='22,5', u='4,5', n1='1318', n2='307', T1='247,5', T2='1113,75', aw='160',
                      gear='23 / 103 · m 2,5', gear_sub='z1 / z2 · β 10,14°', x='0 / 0'),
            label='v1 · original drawing (aw 160)',
        )
    else:
        mn, z1, z2, beta = 3.0, 22, 70, math.radians(10.0)
        aw = 140.0
        # housing laid out around the gears: 10 mm tip clearance to the walls, 9 mm walls
        WX = (aw + 108.77 + 10.0 + 9.0 + 58.5) / 2      # left wall 58.5 from pinion axis, right wall R_OUT from gear
        X1 = -WX + 58.5
        X2 = X1 + aw
        P.update(
            AW=aw, X1=X1, X2=X2, YA=180.0, MN=mn, Z1=z1, Z2=z2, BETA=beta, XN1=0.24, XN2=-0.2842,
            B1=44.0, B2=42.0, WX=WX, WZ=40.0, IZ=30.0, FLX=WX + 37.14, FLZ=70.0, BRG_IN=36.0,
            R_CAP_P=61.0, R_CAP_G=76.0, R_OUT=127.77, ARC_A0=125.0, LEFT_TOP=None,
            OIL=85.0, GAUGE=(55.0, 118.0, 63.6, 109.3), PAD_R_TOP=275.0, PLATE_L=74.0, PLATE_HZ=30.0,
            WIN_HZ=18.0, SCREW_Z=21.0,
            FLANGE_BOLTS=[(sx * (WX + 18.57), z) for sx in (-1, 1) for z in (52.0, 0.0, -52.0)]
                         + [(X2 + 88.15, 56.0), (X2 + 88.15, -56.0)],
            BLOCK=None,
            FOUND_HOLES=[(sx * (WX + 18.57), sz * 40.0) for sx in (-1, 1) for sz in (-1, 1)],
            WEB_HALF=7.0, RIM_IN=93.5, HOLE_R=71.0, HOLE_r=12.0,
            KEY_IN=dict(b=8.0, h=7.0, t1=4.0, L=40.0, zc=None),
            KEY_GEAR=dict(b=12.0, h=8.0, t1=5.0, L=36.0),
            KEY_OUT=dict(b=14.0, h=9.0, t1=5.5, L=70.0, zc=None),
            NAMEPLATE=(100.0, 152.0, 109.0, 139.0),
            PLATE_TXT=[('REDUCTOR CILINDRIC', 3.1), ('RC-00 v2   P = 11 kW', 2.45), ('u = 3,18    aw = 140 mm', 2.45),
                       ('n1 = 458  n2 = 145 rot/min', 2.25), ('T2 = 721,35 Nm', 2.25)],
            SPEC=dict(P='11', u='3,15', n1='458', n2='145', T1='229,2', T2='721,35', aw='140',
                      gear='22 / 70 · m 3', gear_sub='z1 / z2 · β 10° · x +0,24 / −0,28', x='0,24 / -0,2842'),
            label='v2 · project calculation (aw 140)',
        )
    # ---- derived ----
    g1 = _gear(P['Z1'], P['MN'], P['BETA'], P['XN1'])
    g2 = _gear(P['Z2'], P['MN'], P['BETA'], P['XN2'])
    if version == 'v1':
        ra1, rf1 = g1['d'] / 2 + P['MN'], g1['d'] / 2 - 1.25 * P['MN']
        ra2, rf2 = g2['d'] / 2 + P['MN'], g2['d'] / 2 - 1.25 * P['MN']
    else:  # tip/root diameters as corrected in the PDF (tip shortening with xsum = -0,0442)
        aw, m = P['AW'], P['MN']
        ra1 = (2 * aw - m * (P['Z2'] / math.cos(P['BETA']) - 2 + 2 * P['XN2'])) / 2      # 74,46
        ra2 = (2 * aw - m * (P['Z1'] / math.cos(P['BETA']) - 2 + 2 * P['XN1'])) / 2      # 217,54
        rf1 = (g1['d'] - 2 * m * (1.25 - P['XN1'])) / 2                                  # 60,96
        rf2 = (g2['d'] - 2 * m * (1.25 - P['XN2'])) / 2                                  # 204,04
    g1.update(ra=ra1, rf=rf1)
    g2.update(ra=ra2, rf=rf2)
    P['G1'], P['G2'] = g1, g2
    P['GEAR_PHASE2'] = 0.0 if P['Z2'] % 2 else math.pi / P['Z2']   # put a tooth space on the line of centres
    if P['LEFT_TOP'] is None:  # keep the original 20,2 deg inspection slope
        sx = P['X2'] + P['R_OUT'] * math.cos(math.radians(P['ARC_A0']))
        sy = P['YA'] + P['R_OUT'] * math.sin(math.radians(P['ARC_A0']))
        P['LEFT_TOP'] = sy - (sx + P['WX']) * math.tan(math.radians(20.21))
    P['IX'] = P['WX'] - P['WALL']
    P['TOP'] = P['YA'] + P['R_OUT']
    P['FL_LO'] = P['YA'] - P['FL_T']
    P['FL_UP'] = P['YA'] + P['FL_T']
    P['BOSS_FACE'] = P['FLZ']
    P['BRG_P'] = dict(P['BRG_P'], x=P['X1'], R=P['R_CAP_P'])
    P['BRG_G'] = dict(P['BRG_G'], x=P['X2'], R=P['R_CAP_G'])
    cap_out = P['BOSS_FACE'] + P['CAP_T']
    P['IN_END'] = cap_out + P['IN_END_L']
    P['OUT_STEP'] = -(P['BRG_IN'] + P['BRG_G']['T'])
    P['OUT_END'] = P['OUT_STEP'] - P['OUT_END_L']
    if P['KEY_IN']['zc'] is None:
        P['KEY_IN']['zc'] = cap_out + P['IN_END_L'] / 2
    if P['KEY_OUT']['zc'] is None:
        P['KEY_OUT']['zc'] = -(cap_out + 10.0 + P['KEY_OUT']['L'] / 2)
    # inspection slope (cover, left)
    sx = P['X2'] + P['R_OUT'] * math.cos(math.radians(P['ARC_A0']))
    sy = P['YA'] + P['R_OUT'] * math.sin(math.radians(P['ARC_A0']))
    ax, ay = -P['WX'], P['LEFT_TOP']
    L = math.hypot(sx - ax, sy - ay)
    P['SLOPE'] = dict(A=(ax, ay), S=(sx, sy), D=((sx - ax) / L, (sy - ay) / L), N=(-(sy - ay) / L, (sx - ax) / L), L=L)
    P['PAD_L_X1'] = -P['WX'] + 37.14
    P['PAD_L_TOP'] = ay + (P['PAD_L_X1'] - ax) * (sy - ay) / (sx - ax) + 0.62
    s0 = (P['PAD_L_X1'] + 2.26 - ax) / P['SLOPE']['D'][0]
    P['VIZ_S0'], P['VIZ_S1'] = s0, s0 + P['PLATE_L']
    P['VIZ_SCREWS'] = (s0 + 11.3, s0 + P['PLATE_L'] - 11.45)
    P['BREATHER_S'] = s0 + P['PLATE_L'] / 2
    P['EYE_L'] = (-P['WX'] + 18.57, P['PAD_L_TOP'])
    P['EYE_R'] = (P['WX'] - 20.0, P['PAD_R_TOP'])
    P['PAD_R'] = (P['WX'] - 35.71, P['WX'] - 4.29)
    return P


if __name__ == '__main__':
    for v in ('v1', 'v2'):
        P = get(v)
        g1, g2 = P['G1'], P['G2']
        print(v, f"X1={P['X1']:.2f} X2={P['X2']:.2f} WX={P['WX']:.2f} TOP={P['TOP']:.2f} LEFT_TOP={P['LEFT_TOP']:.2f}",
              f"d1={g1['d']:.2f} da1={2*g1['ra']:.2f} df1={2*g1['rf']:.2f} d2={g2['d']:.2f} da2={2*g2['ra']:.2f} df2={2*g2['rf']:.2f}",
              f"IN_END={P['IN_END']:.2f} OUT_END={P['OUT_END']:.2f} slopeL={P['SLOPE']['L']:.1f} viz={P['VIZ_S0']:.1f}-{P['VIZ_S1']:.1f}",
              f"keys in {P['KEY_IN']['zc']:.1f} out {P['KEY_OUT']['zc']:.1f}")
