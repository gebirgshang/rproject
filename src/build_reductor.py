"""
RC-00  REDUCTOR CILINDRIC CU O TREAPTA  -  LOD 400 3D model builder (Blender 5.x, background)

    blender -b --factory-startup --python build_reductor.py -- <out_root> [--v2] [--render] [--quick] [--views=01,05]

Source: Ansamblu_Stoian_Alin.dwg (front elevation + plan view, 1:1, mm) and the technical
characteristics block: P = 22,5 kW, u = 4,5, n1 = 1318 rpm, n2 = 307 rpm, aw = 160 mm,
bearings 30206 / 30208.

Model coordinate system (mm), identical to the three.js viewer:
    X  along the line of centres (pinion left, gear right), 0 = middle of the base
    Y  up, 0 = underside of the base
    Z  toward the observer of the front elevation (input shaft end), 0 = gearbox mid-plane
Drawing -> model:  X = x - 521.48 ; Y = y_elev - 454.61 ; Z = 218.18 - y_plan
Blender is Z-up, so every point is stored as (X, -Z, Y); the glTF exporter maps it back.
"""
import bpy, bmesh, math, sys, os, time
from mathutils import Vector, Matrix

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
ROOT_OUT = os.path.abspath(argv[0] if argv and not argv[0].startswith('--') else '.')
RENDER = '--render' in argv
QUICK = '--quick' in argv
TAU = 2 * math.pi
T0 = time.time()


def log(*a):
    print(f'[{time.time() - T0:7.1f}s]', *a, flush=True)


# =====================================================================================
#  Design parameters (src/design.py, one set per version)
# =====================================================================================
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design  # noqa: E402
VERSION = 'v2' if '--v2' in argv else 'v1'
P = design.get(VERSION)
YA, X1, X2 = P['YA'], P['X1'], P['X2']
FLX, FLZ, FLR = P['FLX'], P['FLZ'], P['FLR']
WX, WZ = P['WX'], P['WZ']
IX, IZ = P['IX'], P['IZ']
BASE_T, FLOOR = P['BASE_T'], P['FLOOR']
FL_LO, FL_UP = P['FL_LO'], P['FL_UP']
BOSS_FACE, CAP_T, BRG_IN, OIL_LEVEL = P['BOSS_FACE'], P['CAP_T'], P['BRG_IN'], P['OIL']
MN, Z1, Z2, BETA = P['MN'], P['Z1'], P['Z2'], P['BETA']
B1, B2 = P['B1'], P['B2']
PIN, GEA = P['BRG_P'], P['BRG_G']
FLANGE_BOLTS, FOUND_HOLES = P['FLANGE_BOLTS'], P['FOUND_HOLES']
BLOCK = P['BLOCK']
BRG_BOLTS = BLOCK['bolts'] if BLOCK else []
SL_A = Vector(P['SLOPE']['A'])
SL_S = Vector(P['SLOPE']['S'])
SL_D = Vector(P['SLOPE']['D'])
SL_N = Vector(P['SLOPE']['N'])          # outward normal (up-left)
VIZ_S0, VIZ_S1 = P['VIZ_S0'], P['VIZ_S1']


def slope_pt(s, n, z=0.0):
    p = SL_A + SL_D * s + SL_N * n
    return (p.x, p.y, z)


D3 = Vector((SL_D.x, SL_D.y, 0.0))
N3 = Vector((SL_N.x, SL_N.y, 0.0))
Z3 = Vector((0.0, 0.0, 1.0))


# =====================================================================================
#  Geometry helpers (all in model coordinates)
# =====================================================================================
def T(p):
    return (p[0], -p[2], p[1])


class Geo:
    def __init__(self, v=(), f=(), mat=None):
        self.v = [tuple(p) for p in v]
        self.f = [list(x) for x in f]
        self.m = [mat] * len(self.f)

    def add(self, g, mat=None):
        o = len(self.v)
        self.v += g.v
        self.f += [[i + o for i in fc] for fc in g.f]
        self.m += ([mat] * len(g.f)) if mat else list(g.m)
        return self

    def setmat(self, mat):
        self.m = [mat] * len(self.f)
        return self


def basis(axis):
    a = Vector(axis).normalized()
    h = Vector((0, 1, 0)) if abs(a.y) < 0.9 else Vector((1, 0, 0))
    e1 = h.cross(a).normalized()
    e2 = a.cross(e1)
    return a, e1, e2


def box(x0, x1, y0, y1, z0, z1, mat=None):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
    return Geo(v, f, mat)


def obox(c, axes, half, mat=None):
    c = Vector(c)
    A = [Vector(x).normalized() for x in axes]
    v = []
    for sz in (-1, 1):
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            v.append(tuple(c + A[0] * sx * half[0] + A[1] * sy * half[1] + A[2] * sz * half[2]))
    f = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
    return Geo(v, f, mat)


def lathe(profile, c=(0, 0, 0), axis=(0, 0, 1), seg=64, phase=0.0, mat=None):
    """Revolve a closed (r, h) profile around axis through c."""
    a, e1, e2 = basis(axis)
    c = Vector(c)
    cs = [(math.cos(phase + TAU * j / seg), math.sin(phase + TAU * j / seg)) for j in range(seg)]
    v, idx = [], []
    for r, h in profile:
        base = c + a * h
        if r < 1e-7:
            idx.append([len(v)])
            v.append(tuple(base))
        else:
            ring = []
            for co, si in cs:
                ring.append(len(v))
                v.append(tuple(base + (e1 * co + e2 * si) * r))
            idx.append(ring)
    f = []
    n = len(profile)
    for i in range(n):
        A, B = idx[i], idx[(i + 1) % n]
        if len(A) == 1 and len(B) == 1:
            continue
        for j in range(seg):
            j1 = (j + 1) % seg
            if len(A) == 1:
                f.append([A[0], B[j1], B[j]])
            elif len(B) == 1:
                f.append([A[j], A[j1], B[0]])
            else:
                f.append([A[j], A[j1], B[j1], B[j]])
    return Geo(v, f, mat)


def cyl(c, axis, r, h0, h1, seg=48, mat=None, phase=0.0):
    lo, hi = min(h0, h1), max(h0, h1)
    return lathe([(0, lo), (r, lo), (r, hi), (0, hi)], c, axis, seg, phase, mat)


def prism(poly, plane, a0, a1, mat=None):
    """Extrude a 2D polygon. plane 'xy' -> along Z, 'zy' (u=Z, v=Y) -> along X, 'xz' (u=X, v=Z) -> along Y."""
    def P(u, w, a):
        if plane == 'xy':
            return (u, w, a)
        if plane == 'zy':
            return (a, w, u)
        return (u, a, w)
    n = len(poly)
    v = [P(u, w, a0) for u, w in poly] + [P(u, w, a1) for u, w in poly]
    f = [list(range(n))[::-1], list(range(n, 2 * n))]
    for i in range(n):
        j = (i + 1) % n
        f.append([i, j, n + j, n + i])
    return Geo(v, f, mat)


def rrect(x0, x1, y0, y1, r, seg=10):
    pts = []
    for cx, cy, a0 in ((x1 - r, y0 + r, -90), (x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180)):
        for k in range(seg + 1):
            t = math.radians(a0 + 90 * k / seg)
            pts.append((cx + r * math.cos(t), cy + r * math.sin(t)))
    return pts


def stadium(uc, vc, L, b, seg=12):
    """Slot outline, long axis along u."""
    r = b / 2
    pts = []
    for k in range(seg + 1):
        t = -math.pi / 2 + math.pi * k / seg
        pts.append((uc + L / 2 - r + r * math.cos(t), vc + r * math.sin(t)))
    for k in range(seg + 1):
        t = math.pi / 2 + math.pi * k / seg
        pts.append((uc - L / 2 + r + r * math.cos(t), vc + r * math.sin(t)))
    return pts


def torus(c, axis, R, r, s1=48, s2=16, mat=None):
    a, e1, e2 = basis(axis)
    c = Vector(c)
    v, f = [], []
    for i in range(s1):
        t = TAU * i / s1
        d = e1 * math.cos(t) + e2 * math.sin(t)
        for j in range(s2):
            p = TAU * j / s2
            v.append(tuple(c + d * (R + r * math.cos(p)) + a * (r * math.sin(p))))
    for i in range(s1):
        for j in range(s2):
            i1, j1 = (i + 1) % s1, (j + 1) % s2
            f.append([i * s2 + j, i1 * s2 + j, i1 * s2 + j1, i * s2 + j1])
    return Geo(v, f, mat)


def place(g, origin, wdir, rot=0.0):
    """Map local (x, y, w) -> origin + x e1 + y e2 + w wdir."""
    a, e1, e2 = basis(wdir)
    o = Vector(origin)
    cr, sr = math.cos(rot), math.sin(rot)
    g.v = [tuple(o + e1 * (p[0] * cr - p[1] * sr) + e2 * (p[0] * sr + p[1] * cr) + a * p[2]) for p in g.v]
    return g


def hexsolid(s, h, rin=0.0, ch_top=True, ch_bot=False, sps=4, mat=None):
    """Hexagon prism along local w (0..h), across flats s, 30 deg chamfers, optional bore."""
    R = s / math.sqrt(3)
    outer = []
    for k in range(6):
        p0 = (R * math.cos(k * math.pi / 3), R * math.sin(k * math.pi / 3))
        p1 = (R * math.cos((k + 1) * math.pi / 3), R * math.sin((k + 1) * math.pi / 3))
        for j in range(sps):
            t = j / sps
            outer.append((p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t))
    N = len(outer)
    c = min(0.09 * s, 0.18 * h)
    rch = s / 2 * 0.985

    def clip(pt):
        r = math.hypot(*pt)
        return pt if r <= rch else (pt[0] * rch / r, pt[1] * rch / r)
    rings = [(0.0, [clip(p) for p in outer] if ch_bot else outer)]
    if ch_bot:
        rings.append((c, outer))
    if ch_top:
        rings.append((h - c, outer))
    rings.append((h, [clip(p) for p in outer] if ch_top else outer))
    v, f = [], []
    for w, pts in rings:
        v += [(x, y, w) for x, y in pts]
    nr = len(rings)
    for k in range(nr - 1):
        for i in range(N):
            j = (i + 1) % N
            f.append([k * N + i, k * N + j, (k + 1) * N + j, (k + 1) * N + i])
    if rin <= 0:
        f.append(list(range(N))[::-1])
        f.append(list(range((nr - 1) * N, nr * N)))
    else:
        b0 = len(v)
        for w in (0.0, h):
            for x, y in outer:
                a = math.atan2(y, x)
                v.append((rin * math.cos(a), rin * math.sin(a), w))
        b1 = b0 + N
        top = (nr - 1) * N
        for i in range(N):
            j = (i + 1) % N
            f.append([i, j, b0 + j, b0 + i])                  # bottom annulus
            f.append([top + i, top + j, b1 + j, b1 + i])      # top annulus
            f.append([b0 + i, b0 + j, b1 + j, b1 + i])        # bore
    return Geo(v, f, mat)


def thread_shank(d, L, thr, pitch, seg=24):
    """(r, w) lathe profile of a bolt shank from w=0 down to w=-L with V-ring thread."""
    r = d / 2
    rm = r - 0.6134 * pitch
    pts = [(0, 0.0), (r, 0.0), (r, -(L - thr))]
    w = -(L - thr)
    while w - pitch > -L + 1.2 * pitch:
        pts += [(rm, w - pitch / 2), (r, w - pitch)]
        w -= pitch
    pts += [(rm, -L + 0.2), (rm - 0.3, -L), (0, -L)]
    return pts


# ---------------------------------------- gears ------------------------------------
def gear_profile(z, mn, beta, npf=9, xn=0.0, ra=None, rf=None):
    an = math.radians(20)
    mt = mn / math.cos(beta)
    at = math.atan(math.tan(an) / math.cos(beta))
    r = z * mt / 2
    rb = r * math.cos(at)
    ra = ra if ra else r + mn * (1 + xn)
    rf = rf if rf else r - mn * (1.25 - xn)
    s0 = (math.pi / 2 + 2 * xn * math.tan(an)) / z      # half tooth angle on the reference circle

    def inv(x):
        return math.tan(x) - x

    def th(rr):
        rr = max(rr, rb)
        return s0 + inv(at) - inv(math.acos(min(1.0, rb / rr)))
    r0 = max(rf, rb)
    radii = [r0 + (ra - r0) * i / (npf - 1) for i in range(npf)]
    pitch = TAU / z
    pts = []

    def pol(rr, t):
        return (rr * math.cos(t), rr * math.sin(t))
    for k in range(z):
        c = k * pitch
        if rf < rb:
            pts.append(pol(rf, c - th(rb)))
        for rr in radii:
            pts.append(pol(rr, c - th(rr)))
        t0 = th(ra)
        for q in (1, 2):
            pts.append(pol(ra, c - t0 + 2 * t0 * q / 3))
        for rr in reversed(radii):
            pts.append(pol(rr, c + th(rr)))
        if rf < rb:
            pts.append(pol(rf, c + th(rb)))
        a0 = c + th(r0)
        a1 = c + pitch - th(r0)
        for q in (1, 2, 3):
            pts.append(pol(rf, a0 + (a1 - a0) * q / 4))
    return pts, dict(r=r, ra=ra, rf=rf, rb=rb, tip_half=th(ra), mt=mt, at=at)


def gear_geo(z, mn, beta, width, center, rin=None, ch=0.8, mat=None, xn=0.0, ra=None, rf=None, phase=0.0):
    pts, d = gear_profile(z, mn, abs(beta), xn=xn, ra=ra, rf=rf)
    if phase:
        cp, sp = math.cos(phase), math.sin(phase)
        pts = [(x * cp - y * sp, x * sp + y * cp) for x, y in pts]
    r, ra = d['r'], d['ra']
    tb = math.tan(beta)
    twist = width * abs(tb) / r
    nmid = max(2, int(math.degrees(twist) / 1.5) + 1)
    zs = [-width / 2, -width / 2 + ch] + [-width / 2 + ch + (width - 2 * ch) * i / nmid for i in range(1, nmid)] \
        + [width / 2 - ch, width / 2]
    cx, cy, cz = center
    v, f = [], []
    N = len(pts)
    for zi, zz in enumerate(zs):
        end = zi in (0, len(zs) - 1)
        rot = zz * tb / r
        cr, sr = math.cos(rot), math.sin(rot)
        for x, y in pts:
            if end:
                rr = math.hypot(x, y)
                if rr > ra - ch:
                    s = (ra - ch) / rr
                    x, y = x * s, y * s
            v.append((cx + x * cr - y * sr, cy + x * sr + y * cr, cz + zz))
    nz = len(zs)
    for zi in range(nz - 1):
        o0, o1 = zi * N, (zi + 1) * N
        for i in range(N):
            j = (i + 1) % N
            f.append([o0 + i, o0 + j, o1 + j, o1 + i])
    if rin is None:
        f.append(list(range(N))[::-1])
        f.append(list(range((nz - 1) * N, nz * N)))
    else:
        bases = []
        for zi in (0, nz - 1):
            base = len(v)
            bases.append(base)
            for i in range(N):
                vx, vy, vz = v[zi * N + i]
                ang = math.atan2(vy - cy, vx - cx)
                v.append((cx + rin * math.cos(ang), cy + rin * math.sin(ang), vz))
            for i in range(N):
                j = (i + 1) % N
                f.append([zi * N + i, zi * N + j, base + j, base + i])
        b0, b1 = bases
        for i in range(N):
            j = (i + 1) % N
            f.append([b0 + i, b0 + j, b1 + j, b1 + i])
    return Geo(v, f, mat), d


# =====================================================================================
#  Blender plumbing
# =====================================================================================
bpy.ops.wm.read_factory_settings(use_empty=True)
SCN = bpy.context.scene
COL = bpy.data.collections.new('RC-00')
SCN.collection.children.link(COL)
TMP = bpy.data.collections.new('_tmp')
SCN.collection.children.link(TMP)
ORIG = {}
MAT = {}
SOLVER = ['MANIFOLD']


def srgb(h):
    h = h.lstrip('#')
    c = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return tuple((x / 12.92) if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)


def mk_mat(key, name, hexcol, metal=0.0, rough=0.5, alpha=1.0, transm=0.0, ior=1.45, coat=0.0):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except Exception:
        pass
    bs = m.node_tree.nodes.get('Principled BSDF')
    col = srgb(hexcol)

    def setin(n, val):
        try:
            bs.inputs[n].default_value = val
        except Exception:
            pass
    setin('Base Color', (*col, 1.0))
    setin('Metallic', metal)
    setin('Roughness', rough)
    setin('IOR', ior)
    if coat:
        setin('Coat Weight', coat)
        setin('Coat Roughness', 0.25)
    if transm:
        setin('Transmission Weight', transm)
    if alpha < 1:
        setin('Alpha', alpha)
        for attr, val in (('surface_render_method', 'BLENDED'), ('blend_method', 'BLEND')):
            try:
                setattr(m, attr, val)
            except Exception:
                pass
    m.diffuse_color = (*col, alpha)
    m.metallic, m.roughness = metal, rough
    MAT[key] = m
    return m


mk_mat('paint', 'Fc200 vopsit RAL 5001', '#2f5573', 0.0, 0.42, coat=0.35)
mk_mat('paint_in', 'Fc200 vopsea interioara', '#b5563a', 0.0, 0.6)
mk_mat('mach', 'Fc200 prelucrat', '#9aa0a6', 1.0, 0.34)
mk_mat('steel', 'Otel 17MnCr10 rectificat', '#c8ccd1', 1.0, 0.22)
mk_mat('gear', 'Otel 17MnCr10 cementat', '#aeb3b9', 1.0, 0.27)
mk_mat('brg', 'Otel rulmenti 100Cr6', '#dadde1', 1.0, 0.12)
mk_mat('cage', 'Colivie tabla otel', '#6e5a3c', 1.0, 0.38)
mk_mat('rubber', 'NBR cauciuc', '#161616', 0.0, 0.72)
mk_mat('spring', 'Arc otel', '#8d9196', 1.0, 0.3)
mk_mat('bolt', 'Otel 8.8 brunat', '#2d2f33', 0.85, 0.42)
mk_mat('zinc', 'Otel zincat', '#b9bec4', 1.0, 0.3)
mk_mat('key', 'OL 60', '#a9adb3', 1.0, 0.3)
mk_mat('brass', 'Alama', '#c2a15e', 1.0, 0.3)
mk_mat('copper', 'Cupru', '#b87333', 1.0, 0.3)
mk_mat('glass', 'Sticla', '#ffffff', 0.0, 0.04, alpha=0.25, transm=1.0, ior=1.5)
mk_mat('oil', 'Ulei TIN 125 EP', '#c8861c', 0.0, 0.08, alpha=0.42)
mk_mat('alu', 'Aluminiu periat', '#c9cdd2', 1.0, 0.33)
mk_mat('text', 'Inscriptionare', '#1b1d21', 0.0, 0.5)
mk_mat('red', 'Marcaj rosu', '#c0392b', 0.0, 0.45)
mk_mat('vent', 'Fund grila ventilatie', '#15191e', 0.0, 0.85)
mk_mat('gasket', 'Garnitura klingerit', '#5d6b4a', 0.0, 0.8)


def new_mesh(name, g, origin=(0, 0, 0)):
    o = Vector(origin)
    me = bpy.data.meshes.new(name)
    me.from_pydata([T(Vector(p) - o) for p in g.v], [], g.f)
    keys = []
    for k in g.m:
        k = k or 'paint'
        if k not in keys:
            keys.append(k)
    for k in keys:
        me.materials.append(MAT[k])
    idx = {k: i for i, k in enumerate(keys)}
    me.polygons.foreach_set('material_index', [idx[k or 'paint'] for k in g.m])
    me.update()
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(me)
    bm.free()
    return me


def shade(me, ang=32):
    n = len(me.polygons)
    me.polygons.foreach_set('use_smooth', [True] * n)
    try:
        me.set_sharp_from_angle(angle=math.radians(ang))
    except Exception:
        try:
            me.use_auto_smooth = True
            me.auto_smooth_angle = math.radians(ang)
        except Exception:
            pass
    me.update()


def link_obj(ob, origin, parent):
    COL.objects.link(ob)
    po = Vector(ORIG.get(parent.name, (0, 0, 0))) if parent else Vector((0, 0, 0))
    if parent:
        ob.parent = parent
    ob.location = T(Vector(origin) - po)
    ORIG[ob.name] = tuple(origin)


def set_props(ob, props):
    for k, v in (props or {}).items():
        ob[k] = v


def make_obj(name, g, origin=(0, 0, 0), parent=None, props=None, smooth=32):
    me = new_mesh(name, g, origin)
    ob = bpy.data.objects.new(name, me)
    link_obj(ob, origin, parent)
    shade(me, smooth)
    set_props(ob, props)
    return ob


def make_empty(name, origin=(0, 0, 0), parent=None, props=None):
    ob = bpy.data.objects.new(name, None)
    ob.empty_display_size = 20
    link_obj(ob, origin, parent)
    set_props(ob, props)
    return ob


def _eval_replace(src_obj):
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    ev = src_obj.evaluated_get(dg)
    return bpy.data.meshes.new_from_object(ev, preserve_all_data_layers=True, depsgraph=dg)


def boolean_mesh(name, base, unions=(), diffs=(), solver=None):
    """CSG in model space. Returns a new mesh (Blender coords, absolute)."""
    solver = solver or SOLVER[0]
    tgt = bpy.data.objects.new(name + '_tgt', new_mesh(name + '_tgt', base))
    TMP.objects.link(tgt)
    junk = [tgt]
    colls = []
    for tag, op, geos in (('U', 'UNION', unions), ('D', 'DIFFERENCE', diffs)):
        if not geos:
            continue
        c = bpy.data.collections.new(name + tag)
        TMP.children.link(c)
        colls.append(c)
        for i, g in enumerate(geos):
            o = bpy.data.objects.new(f'{name}{tag}{i}', new_mesh(f'{name}{tag}{i}', g))
            c.objects.link(o)
            junk.append(o)
        m = tgt.modifiers.new(tag, 'BOOLEAN')
        m.operation = op
        m.operand_type = 'COLLECTION'
        m.collection = c
        try:
            m.solver = solver
        except Exception:
            m.solver = 'EXACT'
        if m.solver == 'EXACT':
            try:
                m.use_self = True
            except Exception:
                pass
        try:
            m.material_mode = 'TRANSFER'
        except Exception:
            pass
    me = _eval_replace(tgt)
    for o in junk:
        d = o.data
        bpy.data.objects.remove(o, do_unlink=True)
        bpy.data.meshes.remove(d)
    for c in colls:
        bpy.data.collections.remove(c)
    if len(me.polygons) == 0 and solver != 'EXACT':
        log(f'  ! {name}: {solver} returned empty, retrying EXACT')
        bpy.data.meshes.remove(me)
        return boolean_mesh(name, base, unions, diffs, 'EXACT')
    return me


def bool_obj(name, base, unions=(), diffs=(), origin=(0, 0, 0), parent=None, props=None, smooth=32):
    t = time.time()
    me = boolean_mesh(name, base, unions, diffs)
    o = Vector(T(origin))
    me.transform(Matrix.Translation(-o))
    me.name = name
    ob = bpy.data.objects.new(name, me)
    link_obj(ob, origin, parent)
    shade(me, smooth)
    set_props(ob, props)
    log(f'  bool {name}: {len(me.polygons)} faces ({time.time() - t:.1f}s)')
    return ob


def bevel(ob, width, segments=1, angle=35):
    m = ob.modifiers.new('bev', 'BEVEL')
    m.width = width
    m.segments = segments
    m.limit_method = 'ANGLE'
    m.angle_limit = math.radians(angle)
    try:
        m.harden_normals = False
    except Exception:
        pass
    me = _eval_replace(ob)
    ob.modifiers.clear()
    old = ob.data
    ob.data = me
    me.name = old.name
    bpy.data.meshes.remove(old)
    shade(me)


def meta(pos, den, mat_spec, std='', note='', explode=(0, 0, 0)):
    return dict(pos=pos, denumire=den, material=mat_spec, stas=std, obs=note, explode=list(explode))


# =====================================================================================
#  Sub-assemblies
# =====================================================================================
ROOT = make_empty('RC-00_Reductor_cilindric')
ROOT.scale = (0.001, 0.001, 0.001)            # glTF in metres
ROOT['units'] = 'mm (root scale 0.001)'
H_LOWER = make_empty('ASM_Corp', parent=ROOT)
H_COVER = make_empty('ASM_Capac', parent=ROOT, props=dict(explode=[0, 300, 0]))
ASM_IN = make_empty('ASM_Arbore_intrare', parent=ROOT, props=dict(explode=[0, 150, 0]))
ASM_OUT = make_empty('ASM_Arbore_iesire', parent=ROOT, props=dict(explode=[0, 150, 0]))
PIN_ROT = make_empty('ROT_pinion', (X1, YA, 0), ASM_IN)
PIN_CAGE = make_empty('ROT_pinion_colivii', (X1, YA, 0), ASM_IN)
GEA_ROT = make_empty('ROT_roata', (X2, YA, 0), ASM_OUT)
GEA_CAGE = make_empty('ROT_roata_colivii', (X2, YA, 0), ASM_OUT)
ASM_CAPS = make_empty('ASM_Capace_rulmenti', parent=ROOT)
ASM_FAST = make_empty('ASM_Asamblari_filetate', parent=ROOT)


def cap_bolt_pts(B):
    out = []
    for q in (45, 135, 225, 315):
        a = math.radians(q)
        out.append((B['x'] + B['pcd'] * math.cos(a), YA + B['pcd'] * math.sin(a)))
    return out


# ------------------------------------------------------------------ housing (pos 1, 2)
def housing_common_diffs(lower):
    d = []
    for B in (PIN, GEA):
        d.append(cyl((B['x'], YA, 0), (0, 0, 1), B['D'] / 2, -120, 120, 128, 'mach'))
        for (x, y) in cap_bolt_pts(B):
            if (y < YA) == lower:
                for s in (1, -1):
                    d.append(cyl((x, y, 0), (0, 0, 1), B['tap'], s * (BOSS_FACE - 20), s * (BOSS_FACE + 5), 20, 'mach'))
    for s in (1, -1):
        d.append(box(-400, 400, -50, 800, s * BOSS_FACE, s * 300, 'mach'))        # machined boss faces
    for (x, z) in FLANGE_BOLTS:
        d.append(cyl((x, 0, z), (0, 1, 0), 6.75, 140, 280, 24, 'mach'))
    for (x, z) in BRG_BOLTS:
        d.append(cyl((x, 0, z), (0, 1, 0), 6.75, 120, 300, 24, 'mach'))
    return d


def build_lower_housing():
    rr = rrect(-FLX, FLX, -FLZ, FLZ, FLR)
    base = prism(rr, 'xz', -0.5, BASE_T)
    U = [box(-WX, WX, BASE_T - 1, YA + 5, -WZ, WZ),
         prism(rr, 'xz', FL_LO, YA + 5)]
    for B in (PIN, GEA):
        for s in (1, -1):
            U.append(cyl((B['x'], YA, 0), (0, 0, 1), B['R'], s * (WZ - 7), s * (BOSS_FACE + 0.6), 128))
    for s in (1, -1):
        if BLOCK:
            U.append(box(BLOCK['x0'], BLOCK['x1'], YA - BLOCK['h'], YA + 5, *sorted((s * (WZ - 7), s * (BOSS_FACE + 0.6)))))
        # vertical ribs under the bearing bosses
        for xr, ytop in ((X1, YA - PIN['R'] + 10.0), (X2, YA - GEA['R'] + 10.0)):
            poly = [(s * (WZ - 1), BASE_T - 1), (s * (WZ + 20), BASE_T - 1), (s * (WZ + 25), ytop - 10), (s * (WZ - 1), ytop)]
            U.append(prism(poly, 'zy', xr - 5.715, xr + 5.715))
    U.append(box(-WX - 20.0, -WX + 1.0, P['GAUGE'][0], P['GAUGE'][1], -14, 14))                          # oil sight gauge body
    U.append(cyl((WX - 1.0, 47.14, 0), (1, 0, 0), 12.86, 0, 12.43, 48))              # drain boss
    D = housing_common_diffs(True)
    for (x0, x1) in GRILLE_X:                                                        # ventilation grille openings
        for s in (1, -1):
            D.append(box(x0, x1, GRILLE_Y[0], GRILLE_Y[1], *sorted((s * (WZ - 3.0), s * (WZ + 10))), 'vent'))
    D += [box(-400, 400, YA, 800, -400, 400, 'mach'),                               # split plane
          box(-400, 400, -50, 0, -400, 400, 'mach'),                                # base underside
          box(-150, 150, -1, 4, -62, 62, 'paint'),                                  # base relief
          box(-IX, IX, FLOOR, 800, -IZ, IZ, 'paint_in'),                            # oil sump / cavity
          box(-WX - 16.0, -WX - 4.0, P['GAUGE'][2], P['GAUGE'][3], -20, 20, 'mach'),                       # sight window
          cyl((WX - 35.0, 47.14, 0), (1, 0, 0), 7.0, 0, 47.5, 24, 'mach')]               # drain hole
    for (x, z) in FLANGE_BOLTS:
        D.append(cyl((x, 0, z), (0, 1, 0), 12.57, 140, FL_LO + 1, 32, 'mach'))     # spot faces (nut side)
    for (x, z) in BRG_BOLTS:
        D.append(cyl((x, 0, z), (0, 1, 0), 12.0, 120, YA - BLOCK['h'] + 1.0, 32, 'mach'))
    for (x, z) in FOUND_HOLES:
        D.append(cyl((x, 0, z), (0, 1, 0), 9.0, -5, 40, 24, 'mach'))
        D.append(cyl((x, 0, z), (0, 1, 0), 15.0, BASE_T - 1, 40, 32, 'mach'))
    return bool_obj('Corp_carcasa', base, U, D, parent=H_LOWER,
                    props=meta('1', 'Corp carcasa', 'Fc 200', 'RC-01', 'Turnat'))


def cover_profiles():
    C = Vector((X2, YA))
    outer = [(-WX, YA - 5), (-WX, P['LEFT_TOP'])]
    a0 = P['ARC_A0']
    for k in range(0, 73):
        t = math.radians(a0 - a0 * k / 72)
        outer.append((C.x + P['R_OUT'] * math.cos(t), C.y + P['R_OUT'] * math.sin(t)))
    outer.append((WX, YA - 5))
    Ri = P['R_OUT'] - P['WALL']
    A2 = SL_A - SL_N * 9.0
    # x = -IX on the offset slope
    t1 = (-IX - A2.x) / SL_D.x
    p1 = A2 + SL_D * t1
    # intersection offset slope / inner arc
    f = A2 - C
    b = 2 * f.dot(SL_D)
    cc = f.dot(f) - Ri * Ri
    t2 = (-b - math.sqrt(b * b - 4 * cc)) / 2
    p2 = A2 + SL_D * t2
    a2 = math.degrees(math.atan2(p2.y - C.y, p2.x - C.x))
    inner = [(-IX, YA - 15), (p1.x, p1.y)]
    n = 64
    for k in range(0, n + 1):
        t = math.radians(a2 - a2 * k / n)
        inner.append((C.x + Ri * math.cos(t), C.y + Ri * math.sin(t)))
    inner.append((IX, YA - 15))
    return outer, inner


def build_cover():
    outer, inner = cover_profiles()
    rr = rrect(-FLX, FLX, -FLZ, FLZ, FLR)
    base = prism(outer, 'xy', -WZ, WZ)
    U = [prism(rr, 'xz', YA - 5, FL_UP)]
    for B in (PIN, GEA):
        for s in (1, -1):
            U.append(cyl((B['x'], YA, 0), (0, 0, 1), B['R'], s * (WZ - 7), s * (BOSS_FACE + 0.6), 128))
    for s in (1, -1):
        if BLOCK:
            U.append(box(BLOCK['x0'], BLOCK['x1'], YA - 5, YA + BLOCK['h'], *sorted((s * (WZ - 7), s * (BOSS_FACE + 0.6)))))
        poly = [(s * (WZ - 1), YA), (s * (WZ + 25), YA), (s * (WZ + 25), P['TOP'] - 34.86), (s * (WZ - 1), P['TOP'] - 4.86)]
        U.append(prism(poly, 'zy', X2 - 5.715, X2 + 5.715))                        # rib over gear boss
    U.append(box(-WX, P['PAD_L_X1'], P['LEFT_TOP'] - 13.0, P['PAD_L_TOP'], -20, 20))                            # lifting pad left
    U.append(box(P['PAD_R'][0], P['PAD_R'][1], YA + 21.57, P['PAD_R_TOP'], -20, 20))                          # lifting pad right
    sc = (VIZ_S0 + VIZ_S1) / 2
    U.append(obox(slope_pt(sc, -0.5), (D3, N3, Z3), ((VIZ_S1 - VIZ_S0) / 2, 5.5, P['PLATE_HZ'])))  # inspection pad
    D = housing_common_diffs(False)
    D += [box(-400, 400, -100, YA, -400, 400, 'mach'),
          prism(inner, 'xy', -IZ, IZ, 'paint_in'),
          obox(slope_pt(sc, -9.5), (D3, N3, Z3), ((VIZ_S1 - VIZ_S0) / 2 - 14.3, 15.5, P['WIN_HZ']), 'mach')]      # inspection opening
    for (x, z) in FLANGE_BOLTS:
        D.append(cyl((x, 0, z), (0, 1, 0), 12.57, FL_UP - 1, 280, 32, 'mach'))
    for (x, z) in BRG_BOLTS:
        D.append(cyl((x, 0, z), (0, 1, 0), 12.0, YA + BLOCK['h'] - 1.0, YA + BLOCK['h'] + 6.0, 32, 'mach'))
    for s_ in P['VIZ_SCREWS']:
        for z in (P['SCREW_Z'], -P['SCREW_Z']):
            D.append(cyl(slope_pt(s_, 0, z), N3, 2.5, -8, 6, 16, 'mach'))
    D.append(cyl((P['EYE_L'][0], 0, 0), (0, 1, 0), 5.1, P['PAD_L_TOP'] - 34.0, P['PAD_L_TOP'] + 11.0, 24, 'mach'))
    D.append(cyl((P['EYE_R'][0], 0, 0), (0, 1, 0), 5.1, P['PAD_R_TOP'] - 36.0, P['PAD_R_TOP'] + 14.0, 24, 'mach'))
    return bool_obj('Capac_carcasa', base, U, D, parent=H_COVER,
                    props=meta('2', 'Capac carcasa', 'Fc 200', 'RC-02', 'Turnat'))


# ------------------------------------------------------------------ shafts & gears
def keyseat(xc, zc, L, b, y0, y1, mat='mach'):
    st = stadium(zc, 0, L, b)
    poly = [(xc + p[1], p[0]) for p in st]
    return prism(poly, 'xz', y0, y1, mat)


def key_geo(xc, zc, L, b, y0, h, mat='key'):
    st = stadium(zc, 0, L, b)
    poly = [(xc + p[1], p[0]) for p in st]
    return prism(poly, 'xz', y0, y0 + h, mat)


def build_pinion_shaft():
    zf, zb = P['IN_END'], -(BRG_IN + PIN['T'] - 1.0)
    zo = BRG_IN + PIN['T']
    prof = [(0, zf - 3.98), (2.3, zf), (18.5, zf), (20.0, zf - 1.5), (20.0, zo + 1.79), (21.43, zo + 0.39),
            (21.43, 49.37), (22.23, BRG_IN), (24.91, BRG_IN), (25.71, BRG_IN - 0.8),
            (25.71, -BRG_IN + 0.8), (24.91, -BRG_IN), (22.23, -BRG_IN), (21.43, -49.37),
            (21.43, zb + 1.0), (20.43, zb), (2.3, zb), (0, zb + 3.98)]
    shaft = lathe(prof, (X1, YA, 0), (0, 0, 1), 72, mat='steel')
    g1 = P['G1']
    teeth, d = gear_geo(Z1, MN, BETA, B1, (X1, YA, 0), None, 0.8, 'gear', xn=g1['xn'], ra=g1['ra'], rf=g1['rf'])
    KI = P['KEY_IN']
    ky = YA + P['SEAT_IN_R'] - 1.43 - KI['t1']
    ks = keyseat(X1, KI['zc'], KI['L'], KI['b'], ky, ky + 10.0)
    ob = bool_obj('Arbore_pinion', shaft, [teeth], [ks], origin=(X1, YA, 0), parent=PIN_ROT,
                  props=meta('3', 'Arbore-pinion', '17MnCr10', 'RC-03',
                             f'z1={Z1}, mn={MN}, beta={math.degrees(BETA):.2f} deg (stanga), xn1={g1["xn"]:+.4f}'))
    log(f'  pinion d={d["r"] * 2:.2f} da={d["ra"] * 2:.2f} df={d["rf"] * 2:.2f}')
    k = make_obj('Pana_A8x7x40', key_geo(X1, KI['zc'], KI['L'], KI['b'], ky, KI['h']), (X1, YA, 0), PIN_ROT,
                 meta('14', 'Pana A 8x7x40', 'OL 60', 'STAS 10028', explode=(0, 35, 0)))
    bevel(k, 0.35)
    return ob


def build_output_shaft():
    zf, zb, zs = BRG_IN + GEA['T'] - 1.0, P['OUT_END'], P['OUT_STEP']
    prof = [(0, zf - 3.98), (2.3, zf), (27.57, zf), (28.57, zf - 1.0), (28.57, zs + 0.79), (27.77, zs),
            (26.0, zs), (25.0, zs - 1.0), (25.0, zb + 1.5), (23.5, zb), (2.3, zb), (0, zb + 3.98)]
    shaft = lathe(prof, (X2, YA, 0), (0, 0, 1), 80, mat='steel')
    KG, KO = P['KEY_GEAR'], P['KEY_OUT']
    yg = YA + 28.57 - KG['t1']
    yo = YA + 25.0 - KO['t1']
    D = [keyseat(X2, 0.0, KG['L'], KG['b'], yg, yg + 10.5),
         keyseat(X2, KO['zc'], KO['L'], KO['b'], yo, yo + 10.5)]
    ob = bool_obj('Arbore_condus', shaft, [], D, origin=(X2, YA, 0), parent=GEA_ROT,
                  props=meta('4', 'Arbore condus', '17MnCr10', 'RC-04'))
    k = make_obj(f'Pana_A12x8x{int(KG["L"])}', key_geo(X2, 0.0, KG['L'], KG['b'], yg, KG['h']), (X2, YA, 0), GEA_ROT,
                 meta('15', f'Pana A 12x8 (L={int(KG["L"])} incape in butucul de {B2:g})', 'OL 60', 'STAS 10028', explode=(0, 0, -150)))
    bevel(k, 0.35)
    k = make_obj('Pana_A14x9x70', key_geo(X2, KO['zc'], KO['L'], KO['b'], yo, KO['h']), (X2, YA, 0), GEA_ROT,
                 meta('16', 'Pana A 14x9 (L=70 pe capatul de 110)', 'OL 60', 'STAS 10028', explode=(0, 35, 0)))
    bevel(k, 0.35)
    for s in (1, -1):
        h2 = B2 / 2
        sp = lathe([(28.6, h2 + 0.8), (29.4, h2), (34.91, h2), (35.71, h2 + 0.8), (35.71, BRG_IN - 0.8),
                    (34.91, BRG_IN), (29.4, BRG_IN), (28.6, BRG_IN - 0.8)],
                   (X2, YA, 0), (0, 0, s), 72, mat='steel')
        make_obj(f'Bucsa_distantiera_{"fata" if s > 0 else "spate"}', sp, (X2, YA, 0), GEA_ROT,
                 meta('-', 'Bucsa distantiera 57/71', 'OL 50', '', 'detaliu desen', explode=(0, 0, s * 60)))
    return ob


def build_gear():
    c = (X2, YA, 0)
    g2 = P['G2']
    rim, d = gear_geo(Z2, MN, -BETA, B2, c, P['RIM_IN'], 0.8, 'gear', xn=g2['xn'], ra=g2['ra'], rf=g2['rf'],
                      phase=P['GEAR_PHASE2'])
    h = B2 / 2
    w, ro = P['WEB_HALF'], P['RIM_IN'] + 1.0
    body = lathe([(29.57, h), (47.57, h), (48.57, h - 1.0), (48.57, w + 3.0), (51.57, w), (ro, w),
                  (ro, -w), (51.57, -w), (48.57, -w - 3.0), (48.57, -h + 1.0), (47.57, -h),
                  (29.57, -h), (28.57, -h + 1.0), (28.57, h - 1.0)], c, (0, 0, 1), 128, mat='gear')
    D = [box(X2 - P['KEY_GEAR']['b'] / 2, X2 + P['KEY_GEAR']['b'] / 2, YA + 20.0, YA + 28.57 + 3.3, -40, 40, 'gear')]
    for k in range(6):
        a = TAU * k / 6 + math.pi / 6
        D.append(cyl((X2 + P['HOLE_R'] * math.cos(a), YA + P['HOLE_R'] * math.sin(a), 0), (0, 0, 1), P['HOLE_r'], -20, 20, 48, 'gear'))
    ob = bool_obj('Roata_dintata', body, [rim], D, origin=c, parent=GEA_ROT,
                  props=meta('5', 'Roata dintata', '17MnCr10', 'RC-05',
                             f'z2={Z2}, mn={MN}, beta={math.degrees(BETA):.2f} deg (dreapta), xn2={g2["xn"]:+.4f}'))
    log(f'  gear d={d["r"] * 2:.2f} da={d["ra"] * 2:.2f} df={d["rf"] * 2:.2f}')
    return ob


# ------------------------------------------------------------------ bearings (pos 10, 11)
def build_bearing(B, s, rot_parent, cage_parent, static_parent):
    d, Dd, Tt = B['d'], B['D'], B['T']
    phi, dl = math.radians(12.0), math.radians(2.2)
    Bw, Cw = 0.93 * Tt, 0.81 * Tt
    rc = (d + Dd) / 4
    rw = 0.215 * (Dd - d) / 2
    L = 0.62 * Tt
    ac = 0.52 * Tt
    rl = rw + L / 2 * math.tan(dl)
    rs = rw - L / 2 * math.tan(dl)
    u = Vector((math.cos(phi), -math.sin(phi)))       # (a, r) roller axis, large end inward (X arrangement)
    nn = Vector((math.sin(phi), math.cos(phi)))
    Pc = Vector((ac, rc))
    Pl, Ps = Pc - u * (L / 2), Pc + u * (L / 2)

    def line(p, q):
        return lambda a: p.y + (q.y - p.y) * (a - p.x) / (q.x - p.x)
    rcup = line(Pl + nn * rl, Ps + nn * rs)
    rkon = line(Pl - nn * rl, Ps - nn * rs)
    aF = Tt - Cw
    c0 = (B['x'], YA, s * BRG_IN)
    ax = (0, 0, s)
    cup = lathe([(Dd / 2 - 0.8, aF), (Dd / 2, aF + 0.8), (Dd / 2, Tt - 0.8), (Dd / 2 - 0.8, Tt),
                 (rcup(Tt) + 0.6, Tt), (rcup(Tt - 0.6), Tt - 0.6), (rcup(aF), aF)], c0, ax, 96, mat='brg')
    arib = (Pl - nn * rl).x - 0.25
    rt = rkon(arib) + 0.9 * rl
    cone = lathe([(d / 2 + 0.8, 0), (d / 2, 0.8), (d / 2, Bw - 0.8), (d / 2 + 0.8, Bw), (rkon(Bw), Bw),
                  (rkon(arib), arib), (rt, arib), (rt, 0.6), (rt - 0.6, 0)], c0, ax, 96, mat='brg')
    nroll = int(TAU * rc / (2 * rl + 2.4))
    rollers = Geo()
    cutters = []
    ez = Vector((0, 0, s))
    base = Vector(c0)
    for k in range(nroll):
        th = TAU * k / nroll + (0.3 if s < 0 else 0.0)
        er = Vector((math.cos(th), math.sin(th), 0))
        et = Vector((-math.sin(th), math.cos(th), 0))
        u3 = ez * math.cos(phi) - er * math.sin(phi)
        n3 = ez * math.sin(phi) + er * math.cos(phi)
        cen = base + ez * ac + er * rc
        rollers.add(lathe([(0, -L / 2), (rl - 0.5, -L / 2), (rl, -L / 2 + 0.5), (rs, L / 2 - 0.4),
                           (rs - 0.4, L / 2), (0, L / 2)], cen, u3, 20, mat='brg'))
        cutters.append(obox(cen, (u3, et, n3), (L / 2 + 0.35, rl + 0.12, 3.0), 'cage'))
    # pressed cage: conical band along the pitch line with windows
    band = []
    for t, o in ((-L / 2 - 1.6, -0.45), (L / 2 + 1.6, -0.45), (L / 2 + 1.6, 0.45), (-L / 2 - 1.6, 0.45)):
        p = Pc + u * t + nn * o
        band.append((p.y, p.x))
    cage_geo = lathe(band, c0, ax, 96, mat='cage')
    tag = 'fata' if s > 0 else 'spate'
    lab = B['name']
    ex = (0, 0, s * 75)
    mt = meta(B['pos'], lab, 'RUL 1 (100Cr6)', 'STAS 3041', 'Montaj X', ex)
    make_obj(f'{lab.replace(" ", "_")}_{tag}_inel_exterior', cup, (B['x'], YA, 0), static_parent, mt)
    make_obj(f'{lab.replace(" ", "_")}_{tag}_inel_interior', cone, (B['x'], YA, 0), rot_parent, mt)
    make_obj(f'{lab.replace(" ", "_")}_{tag}_role', rollers, (B['x'], YA, 0), cage_parent, mt)
    bool_obj(f'{lab.replace(" ", "_")}_{tag}_colivie', cage_geo, [], cutters, origin=(B['x'], YA, 0),
             parent=cage_parent, props=mt)
    return nroll


# ------------------------------------------------------------------ caps & seals (6-9, 12, 13)
def seal_geo(d, Dd, b, c, ax):
    ri, ro = d / 2 + 0.05, Dd / 2
    body = lathe([(ri + 4.0, 0.0), (ro - 0.5, 0.0), (ro, 0.5), (ro, b - 0.5), (ro - 0.5, b), (ri + 5.0, b),
                  (ri + 1.0, b - 2.2), (ri + 3.2, b - 3.3), (ri, 2.0), (ri + 2.2, 0.6)], c, ax, 72, mat='rubber')
    a, e1, e2 = basis(ax)
    spring = torus(Vector(c) + a * 2.4, ax, ri + 3.9, 0.75, 72, 8, 'spring')
    return body, spring


def build_caps():
    defs = [  # B, side, through?, pos, name, seal
        (PIN, +1, True, '7', 'Capac trecere 1', (40, 62, 8, '12', 'Simering 40x62x8')),
        (PIN, -1, False, '6', 'Capac rulment orb 1', None),
        (GEA, +1, False, '8', 'Capac rulment orb 2', None),
        (GEA, -1, True, '9', 'Capac trecere 2', (50, 72, 8, '13', 'Simering 50x72x8')),
    ]
    for B, s, thru, pos, name, seal in defs:
        R = B['R']
        Rsp = B['D'] / 2 - 0.04
        dep = BOSS_FACE - (BRG_IN + B['T'])
        rin = 36.0 if B is PIN else 48.0
        c = (B['x'], YA, s * BOSS_FACE)
        ax = (0, 0, s)
        if thru:
            rh = seal[0] / 2 + 1.0
            rp = seal[1] / 2
            prof = [(rh, 0.0), (rh, CAP_T - 8.0), (rp, CAP_T - 8.0), (rp, CAP_T - 0.8), (rp + 0.8, CAP_T),
                    (R - 1.0, CAP_T), (R, CAP_T - 1.0), (R, 0.0), (Rsp, 0.0), (Rsp, -dep + 0.8),
                    (Rsp - 0.8, -dep), (rin, -dep), (rin, 0.0)]
        else:
            prof = [(0, 4.0), (rin - 2, 4.0), (rin, 2.0), (rin, -dep), (Rsp - 0.8, -dep), (Rsp, -dep + 0.8),
                    (Rsp, 0.0), (R, 0.0), (R, CAP_T - 1.0), (R - 1.0, CAP_T), (14.0, CAP_T), (12.0, CAP_T + 1.2),
                    (0, CAP_T + 1.2)]
        g = lathe(prof, c, ax, 128, mat='paint')
        D = []
        for (x, y) in cap_bolt_pts(B):
            D.append(cyl((x, y, 0), (0, 0, 1), B['hole'], s * (BOSS_FACE - 5), s * (BOSS_FACE + CAP_T + 5), 24, 'mach'))
        ex = (0, 0, s * 170)
        bool_obj(f'Capac_{pos}_{name.replace(" ", "_")}', g, [], D, origin=(B['x'], YA, s * BOSS_FACE),
                 parent=ASM_CAPS, props=meta(pos, name, 'Fc 200', f'RC-0{pos}', 'Turnat', ex))
        # shims (garnitura de reglaj) between cap flange and boss
        shim = lathe([(B['D'] / 2 + 0.2, 0.0), (R - 2.0, 0.0), (R - 2.0, 0.5), (B['D'] / 2 + 0.2, 0.5)],
                     (B['x'], YA, s * (BOSS_FACE - 0.25)), ax, 96, mat='gasket')
        make_obj(f'Garnitura_capac_{pos}', shim, (B['x'], YA, s * BOSS_FACE), ASM_CAPS,
                 meta('-', 'Garnitura etansare capac', 'Klingerit', '', 'detaliu', (0, 0, s * 140)))
        if seal:
            sd, sD, sb, spos, sname = seal
            sc = (B['x'], YA, s * (BOSS_FACE + CAP_T - sb))
            body, spring = seal_geo(sd, sD, sb, sc, ax)
            body.add(spring)
            make_obj(sname.replace(' ', '_'), body, (B['x'], YA, s * BOSS_FACE), ASM_CAPS,
                     meta(spos, sname, 'Cauciuc NBR', 'STAS 7950', '', (0, 0, s * 230)))
        # cap screws + washers
        sz, sf, k, Ls, p = B['screw']
        wi, wo, wt = B['wash']
        g = Geo()
        for (x, y) in cap_bolt_pts(B):
            org = (x, y, s * (BOSS_FACE + CAP_T))
            g.add(lathe([(wi / 2, 0), (wo / 2, 0), (wo / 2, wt), (wi / 2, wt)], org, ax, 32, mat='zinc'))
            hd = place(hexsolid(sf, k, mat='bolt'), (x, y, s * (BOSS_FACE + CAP_T + wt)), ax)
            g.add(hd)
            g.add(lathe(thread_shank(sz, Ls, Ls - 4, p), (x, y, s * (BOSS_FACE + CAP_T + wt)), ax, 24, mat='bolt'))
        make_obj(f'Suruburi_capac_{pos}_M{sz}x{int(Ls)}', g, (B['x'], YA, s * BOSS_FACE), ASM_CAPS,
                 meta('-', f'Surub M{sz}x{int(Ls)} + saiba', 'Gr. 8.8', 'SR EN ISO 4017', '4 buc', (0, 0, s * 300)))


# ------------------------------------------------------------------ joint bolts (pos 17)
def build_joint_bolts():
    heads, nuts = Geo(), Geo()
    up = (0, 1, 0)

    def bolt(x, z, top, bot, L):
        heads.add(lathe([(6.5, 0), (12.0, 0), (12.0, 2.5), (6.5, 2.5)], (x, top, z), up, 40, mat='zinc'))
        heads.add(place(hexsolid(18.0, 7.5, mat='bolt'), (x, top + 2.5, z), up, 0.2))
        heads.add(lathe(thread_shank(12.0, L, 30.0, 1.75), (x, top + 2.5, z), up, 24, mat='bolt'))
        nuts.add(lathe([(6.5, 0), (12.0, 0), (12.0, 2.5), (6.5, 2.5)], (x, bot - 2.5, z), up, 40, mat='zinc'))
        nuts.add(place(hexsolid(18.0, 10.8, rin=5.1, ch_top=True, ch_bot=True, mat='bolt'), (x, bot - 13.3, z), up, 0.2))
    for (x, z) in FLANGE_BOLTS:
        bolt(x, z, FL_UP - 1.0, FL_LO + 1.0, 55.0)
    for (x, z) in BRG_BOLTS:
        bolt(x, z, YA + BLOCK['h'] - 1.0, YA - BLOCK['h'] + 1.0, 100.0)
    make_obj('Suruburi_M12_asamblare', heads, (0, 0, 0), ASM_FAST,
             meta('17', 'Surub M12 (6x M12x55 flansa, 2x M12x100 lagare)' if BLOCK else 'Surub M12x55 (8 buc, flansa)', 'Gr. 8.8', 'STAS 4272', 'Flansa', (0, 520, 0)))
    make_obj('Piulite_M12_saibe', nuts, (0, 0, 0), ASM_FAST,
             meta('17', 'Piulita M12 + saiba', 'Gr. 8', 'STAS 4071', '8 buc', (0, -90, 0)))


# ------------------------------------------------------------------ accessories (pos 18)
def build_accessories():
    up = (0, 1, 0)
    # lifting eye bolts
    for nm, x, ycol in (('stanga', P['EYE_L'][0], P['EYE_L'][1]), ('dreapta', P['EYE_R'][0], P['EYE_R'][1])):
        yc = ycol + 25.71
        g = lathe([(0, -18), (5.0, -18), (6.0, -17), (6.0, 0.0), (15.7, 0.0), (15.7, 7.0), (11.0, 8.57),
                   (6.5, 10.5), (0, 10.5)], (x, ycol, 0), up, 48, mat='zinc')
        g.add(torus((x, yc, 0), (0, 0, 1), 15.36, 4.64, 64, 20, 'zinc'))
        make_obj(f'Inel_ridicare_{nm}', g, (x, ycol, 0), H_COVER,
                 meta('18', 'Surub cu inel M12', 'C15', 'DIN 580', 'Ridicare', (0, 70, 0)))
    # inspection cover + gasket + screws + breather
    sc = (VIZ_S0 + VIZ_S1) / 2
    hl = (VIZ_S1 - VIZ_S0) / 2
    gk = obox(slope_pt(sc, 5.4), (D3, N3, Z3), (hl, 0.4, P['PLATE_HZ']), 'gasket')
    make_obj('Garnitura_vizor', gk, slope_pt(sc, 5.4), H_COVER,
             meta('18', 'Garnitura capac vizitare', 'Klingerit', '', '', tuple(N3 * 40)))
    pl = make_obj('Capac_vizitare', obox(slope_pt(sc, 9.33), (D3, N3, Z3), (hl, 3.53, P['PLATE_HZ']), 'paint'),
                  slope_pt(sc, 9.33), H_COVER, meta('18', 'Capac vizitare (vizor)', 'OL 37', '', '', tuple(N3 * 70)))
    bevel(pl, 1.2, 2)
    g = Geo()
    for s_ in P['VIZ_SCREWS']:
        for z in (P['SCREW_Z'], -P['SCREW_Z']):
            o = slope_pt(s_, 12.86, z)
            g.add(place(hexsolid(10.0, 4.0, mat='bolt'), o, N3))
            g.add(lathe(thread_shank(6.0, 16.0, 12.0, 1.0), o, N3, 16, mat='bolt'))
    make_obj('Suruburi_vizor_M6x16', g, slope_pt(sc, 12.86), H_COVER,
             meta('18', 'Surub M6x16', 'Gr. 8.8', 'SR EN ISO 4017', '4 buc', tuple(N3 * 110)))
    sb = P['BREATHER_S']
    o = Vector(slope_pt(sb, 12.86))
    g = place(hexsolid(19.0, 18.57, mat='brass'), o, N3)
    g.add(lathe([(0, 0), (8.0, 0), (8.0, -10.0), (0, -10.0)], o, N3, 32, mat='brass'))
    g.add(lathe([(0, 0), (14.0, 0), (17.15, 2.5), (17.15, 5.0), (14.5, 8.0), (8.0, 10.0), (0, 10.0)],
                o + N3 * 18.57, N3, 64, mat='brass'))
    make_obj('Aerisitor', g, tuple(o), H_COVER,
             meta('18', 'Aerisitor (dop de aerisire)', 'Alama', '', '', tuple(N3 * 130)))
    # drain plug + copper washer
    o = (WX + 11.43, 47.14, 0.0)
    op = (WX + 12.93, 47.14, 0.0)
    g = lathe([(8.2, 0), (13.0, 0), (13.0, 1.5), (8.2, 1.5)], o, (1, 0, 0), 48, mat='copper')
    g2 = place(hexsolid(17.0, 10.0, mat='zinc'), op, (1, 0, 0))
    g2.add(lathe(thread_shank(16.0, 16.0, 14.0, 1.5), op, (1, 0, 0), 24, mat='zinc'))
    make_obj('Saiba_dop_golire', g, o, H_LOWER, meta('18', 'Saiba etansare Cu 16', 'Cupru', 'DIN 7603', '', (50, 0, 0)))
    make_obj('Dop_golire_M16x1.5', g2, op, H_LOWER,
             meta('18', 'Dop golire ulei M16x1,5', 'OL 37', 'DIN 910', '', (90, 0, 0)))
    # oil sight gauge: glass panes, oil column, level marks
    g = Geo()
    for s in (1, -1):
        g.add(box(-WX - 16.0, -WX - 4.0, P['GAUGE'][2], P['GAUGE'][3], *sorted((s * 12.0, s * 13.2))))
    make_obj('Indicator_nivel_sticla', g, (-WX - 10.0, OIL_LEVEL, 0), H_LOWER,
             meta('18', 'Indicator nivel ulei (vizor)', 'Sticla', '', '', (-60, 0, 0)))
    make_obj('Indicator_nivel_ulei', box(-WX - 15.6, -WX - 4.4, P['GAUGE'][2] + 0.2, OIL_LEVEL, -11.8, 11.8, 'oil'), (-WX - 10.0, OIL_LEVEL - 12, 0), H_LOWER,
             meta('18', 'Coloana ulei', 'Ulei', '', '', (-60, 0, 0)))
    g = Geo()
    for s in (1, -1):
        g.add(box(-WX - 18.0, -WX - 2.0, OIL_LEVEL - 0.5, OIL_LEVEL + 0.5, *sorted((s * 14.0, s * 14.35))))
        for yy in (P['GAUGE'][2] + 4.0, P['GAUGE'][3] - 4.0):
            g.add(box(-WX - 16.5, -WX - 3.5, yy - 0.35, yy + 0.35, *sorted((s * 14.0, s * 14.3))), 'text')
    make_obj('Indicator_nivel_marcaje', g, (-WX - 10.0, OIL_LEVEL, 0), H_LOWER,
             meta('18', 'Marcaj nivel ulei', '', '', f'nivel = {OIL_LEVEL:.1f} mm', (-60, 0, 0)))
    # oil bath
    make_obj('Baie_ulei', box(-IX + 0.1, IX - 0.1, FLOOR + 0.05, OIL_LEVEL, -IZ + 0.1, IZ - 0.1, 'oil'), (0, (FLOOR + OIL_LEVEL) / 2, 0),
             H_LOWER, meta('-', 'Baie de ulei (nivel la marcaj)', 'TIN 125 EP', '', '', (0, 0, 0)))


GRILLE_X = ((-WX + 11.43, -WX + 30.0), (WX - 31.43, WX - 11.43))   # drawing: slots Y 35.7..100, pitch 7.14
GRILLE_ROWS = [35.71 + 7.143 * k for k in range(10)]
GRILLE_Y = (GRILLE_ROWS[0] - 4.0, GRILLE_ROWS[-1] + 4.0)


def build_grilles():
    """Ventilation louvre grilles on the front and back walls at both ends: frame + inclined slats over a dark
    recessed opening (the wall behind is not pierced - the oil bath stays sealed)."""
    a = math.radians(40.0)
    for i, (x0, x1) in enumerate(GRILLE_X):
        for s in (1, -1):
            g = Geo()
            y0, y1 = GRILLE_Y
            zf, zt = s * WZ, s * (WZ + 1.6)
            zz = sorted((zf, zt))
            fw = 2.2
            g.add(box(x0 - fw, x1 + fw, y0 - fw, y0, *zz))
            g.add(box(x0 - fw, x1 + fw, y1, y1 + fw, *zz))
            g.add(box(x0 - fw, x0, y0, y1, *zz))
            g.add(box(x1, x1 + fw, y0, y1, *zz))
            xc = (x0 + x1) / 2
            for yk in GRILLE_ROWS:
                v = Vector((0.0, math.cos(a), s * math.sin(a)))      # upper edge outward (rain louvre)
                n = Vector((0.0, -s * math.sin(a), math.cos(a)))
                c = (xc, yk, s * (WZ - 1.05))
                g.add(obox(c, ((1, 0, 0), v, n), ((x1 - x0) / 2, 3.1, 0.55)))
            side = 'fata' if s > 0 else 'spate'
            end = 'stanga' if i == 0 else 'dreapta'
            ob = make_obj(f'Grila_ventilatie_{end}_{side}', g.setmat('paint'), (xc, (y0 + y1) / 2, s * WZ), H_LOWER,
                          meta('-', 'Grila ventilatie (jaluzele)', 'Fc 200', '', 'racire carcasa', (0, 0, s * 45)))
            bevel(ob, 0.3)


def build_nameplate():
    x0, x1, y0, y1 = P['NAMEPLATE']
    z = WZ
    g = box(x0, x1, y0, y1, z, z + 0.8, 'alu')
    for xx in (x0 + 3.0, x1 - 3.0):
        for yy in (y0 + 3.0, y1 - 3.0):
            g.add(lathe([(0, 0), (1.6, 0), (1.6, 0.25), (1.15, 0.85), (0, 1.05)], (xx, yy, z + 0.8), (0, 0, 1), 20, mat='alu'))
    step = (y1 - y0 - 6.0) / len(P['PLATE_TXT'])
    lines = [(t, sz, y1 - 6.0 - i * step) for i, (t, sz) in enumerate(P['PLATE_TXT'])]
    for txt, size, yy in lines:
        cu = bpy.data.curves.new('txt', 'FONT')
        cu.body = txt
        cu.size = size
        cu.align_x = 'CENTER'
        cu.extrude = 0.12
        ob = bpy.data.objects.new('txt', cu)
        TMP.objects.link(ob)
        ob.rotation_euler = (math.radians(90), 0, 0)
        ob.location = T(((x0 + x1) / 2, yy, z + 0.8 + 0.12))
        me = _eval_replace(ob)
        mw = ob.matrix_world.copy()
        verts = []
        for v in me.vertices:
            w = mw @ v.co
            verts.append((w.x, w.z, -w.y))
        g.add(Geo(verts, [list(p.vertices) for p in me.polygons], 'text'))
        bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.meshes.remove(me)
        bpy.data.curves.remove(cu)
    make_obj('Placuta_indicatoare', g, ((x0 + x1) / 2, (y0 + y1) / 2, z), H_LOWER,
             meta('-', 'Placuta indicatoare', 'Al', '', 'caracteristici tehnice', (0, 0, 60)), smooth=20)


# =====================================================================================
def build_all():
    # pick the boolean solver
    t = box(0, 10, 0, 10, 0, 10)
    try:
        me = boolean_mesh('probe', t, [], [box(5, 15, 5, 15, 5, 15)], 'MANIFOLD')
        ok = len(me.polygons) > 0
        bpy.data.meshes.remove(me)
    except Exception as e:
        ok = False
        log('manifold probe failed', e)
    SOLVER[0] = 'MANIFOLD' if ok else 'EXACT'
    log('boolean solver:', SOLVER[0], f'beta={math.degrees(BETA):.3f}')
    build_lower_housing()
    build_cover()
    build_pinion_shaft()
    build_output_shaft()
    build_gear()
    for s in (1, -1):
        build_bearing(PIN, s, PIN_ROT, PIN_CAGE, ASM_IN)
        build_bearing(GEA, s, GEA_ROT, GEA_CAGE, ASM_OUT)
    build_caps()
    build_joint_bolts()
    build_accessories()
    build_nameplate()
    build_grilles()
    for c in list(TMP.children):
        bpy.data.collections.remove(c)
    bpy.data.collections.remove(TMP)
    tri = sum(len(o.data.polygons) for o in COL.objects if o.type == 'MESH')
    log(f'objects: {len([o for o in COL.objects if o.type == "MESH"])} meshes, {tri} faces')


def export():
    os.makedirs(os.path.join(ROOT_OUT, 'model'), exist_ok=True)
    ROOT['version'] = VERSION
    ROOT['label'] = P['label']
    tag = '' if VERSION == 'v1' else '_v2'
    blend = os.path.join(ROOT_OUT, 'model', f'reductor_RC-00{tag}.blend')
    glb = os.path.join(ROOT_OUT, 'model', f'reductor_RC-00{tag}.glb')
    bpy.ops.object.select_all(action='DESELECT')
    kw = dict(filepath=glb, export_format='GLB', use_selection=False, export_extras=True, export_yup=True,
              export_apply=True, export_cameras=False, export_lights=False,
              export_draco_mesh_compression_enable=True, export_draco_mesh_compression_level=7,
              export_draco_position_quantization=16, export_draco_normal_quantization=12)
    try:
        bpy.ops.export_scene.gltf(**kw)
    except TypeError as e:
        log('gltf kw fallback', e)
        for k in ('export_draco_position_quantization', 'export_draco_normal_quantization'):
            kw.pop(k, None)
        bpy.ops.export_scene.gltf(**kw)
    kw2 = dict(kw, filepath=glb.replace('.glb', '_nodraco.glb'), export_draco_mesh_compression_enable=False)
    for k in [k for k in kw2 if k.startswith('export_draco_') and k != 'export_draco_mesh_compression_enable']:
        kw2.pop(k)
    bpy.ops.export_scene.gltf(**kw2)
    log('glb', os.path.getsize(glb) // 1024, 'KB')
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=blend, compress=True)
    log('blend saved')


# =====================================================================================
#  Rendering
# =====================================================================================
def setup_render():
    import numpy  # noqa: F401  (bundled with Blender)
    sc = SCN
    sc.render.engine = 'CYCLES'
    dev = 'CPU'
    try:
        prefs = bpy.context.preferences.addons['cycles'].preferences
        for t in ('OPTIX', 'CUDA'):
            try:
                prefs.compute_device_type = t
                prefs.get_devices()
                if any(d.type == t for d in prefs.devices):
                    for d in prefs.devices:
                        d.use = d.type == t
                    dev = t
                    break
            except Exception:
                pass
    except Exception as e:
        log('gpu', e)
    sc.cycles.device = 'GPU' if dev != 'CPU' else 'CPU'
    log('render device', dev)
    sc.cycles.samples = 48 if QUICK else 160
    sc.cycles.use_denoising = True
    sc.render.film_transparent = True
    sc.render.resolution_x, sc.render.resolution_y = (1200, 900) if QUICK else (2000, 1500)
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = 'PNG'
    sc.render.image_settings.color_mode = 'RGBA'
    try:
        sc.view_settings.view_transform = 'AgX'
        sc.view_settings.look = 'AgX - Medium High Contrast'
    except Exception:
        pass
    # world: soft studio gradient
    w = bpy.data.worlds.new('studio')
    sc.world = w
    try:
        w.use_nodes = True
    except Exception:
        pass
    nt = w.node_tree
    nt.nodes.clear()
    tc = nt.nodes.new('ShaderNodeTexCoord')
    sep = nt.nodes.new('ShaderNodeSeparateXYZ')
    ramp = nt.nodes.new('ShaderNodeValToRGB')
    bg = nt.nodes.new('ShaderNodeBackground')
    out = nt.nodes.new('ShaderNodeOutputWorld')
    nt.links.new(tc.outputs['Generated'], sep.inputs[0])
    nt.links.new(sep.outputs['Z'], ramp.inputs['Fac'])
    ramp.color_ramp.elements[0].position = 0.35
    ramp.color_ramp.elements[0].color = (0.03, 0.033, 0.038, 1)
    ramp.color_ramp.elements[1].position = 0.75
    ramp.color_ramp.elements[1].color = (1.0, 1.0, 1.0, 1)
    nt.links.new(ramp.outputs['Color'], bg.inputs['Color'])
    bg.inputs['Strength'].default_value = 0.27
    nt.links.new(bg.outputs[0], out.inputs[0])
    # lights (metres)
    for nm, pos, power, size in (('key', (-1.1, -1.3, 1.4), 175, 1.2), ('fill', (1.5, -0.6, 0.6), 60, 1.6),
                                  ('rim', (0.5, 1.4, 1.1), 160, 1.0), ('top', (0.0, 0.0, 2.0), 60, 2.0)):
        ld = bpy.data.lights.new(nm, 'AREA')
        ld.energy = power
        ld.size = size
        lo = bpy.data.objects.new(nm, ld)
        sc.collection.objects.link(lo)
        lo.location = pos
        lo.rotation_euler = (Vector((0, 0, 0.17)) - Vector(pos)).to_track_quat('-Z', 'Y').to_euler()
    # shadow catcher floor
    me = bpy.data.meshes.new('floor')
    me.from_pydata([(-6, -6, 0), (6, -6, 0), (6, 6, 0), (-6, 6, 0)], [], [[0, 1, 2, 3]])
    fl = bpy.data.objects.new('floor', me)
    sc.collection.objects.link(fl)
    fl.is_shadow_catcher = True


def look(cam, target, direction, dist):
    t = Vector(target)
    cam.location = t + Vector(direction).normalized() * dist
    cam.rotation_euler = (t - cam.location).to_track_quat('-Z', 'Y').to_euler()


def composite_bg(path):
    import numpy as np
    img = bpy.data.images.load(path, check_existing=False)
    w, h = img.size
    a = np.empty(w * h * 4, np.float32)
    img.pixels.foreach_get(a)
    a = a.reshape(h, w, 4)
    yy = np.linspace(0, 1, h, dtype=np.float32)[:, None, None]
    top = np.array([0.972, 0.976, 0.984], np.float32)
    bot = np.array([0.866, 0.886, 0.91], np.float32)
    bgc = bot + (top - bot) * yy
    al = a[..., 3:4]
    rgb = a[..., :3] * al + bgc * (1 - al)
    outp = np.concatenate([rgb, np.ones_like(al)], axis=2).astype(np.float32)
    im2 = bpy.data.images.new('comp', w, h, alpha=False)
    im2.pixels.foreach_set(outp.ravel())
    im2.filepath_raw = path
    im2.file_format = 'PNG'
    im2.save()
    bpy.data.images.remove(img)
    bpy.data.images.remove(im2)


def set_explode(f):
    for o in COL.objects:
        ex = o.get('explode')
        base = o.get('_base_loc')
        if base is None:
            o['_base_loc'] = list(o.location)
            base = o['_base_loc']
        if ex is not None:
            o.location = Vector(base) + Vector(T(ex)) * f
        else:
            o.location = Vector(base)


def render_views():
    setup_render()
    rdir = os.path.join(ROOT_OUT, 'renders')
    os.makedirs(rdir, exist_ok=True)
    cd = bpy.data.cameras.new('cam')
    cam = bpy.data.objects.new('cam', cd)
    SCN.collection.objects.link(cam)
    SCN.camera = cam
    cd.clip_start, cd.clip_end = 0.01, 50
    ctr = (0, 0, 0.17)
    cover = [o for o in COL.objects if o.parent == H_COVER or o == H_COVER]
    oil = [o for o in COL.objects if o.name.startswith('Baie_ulei')]
    views = [
        # name, ortho_scale/None, direction (blender), dist, lens, explode, hide_cover, target
        ('01_izometric', 0.78, (1, -1, 1), 3.0, None, 0, False, ctr),
        ('02_izometric_spate', 0.78, (-1, 1, 1), 3.0, None, 0, False, ctr),
        ('03_perspectiva_fata', None, (0.55, -1.0, 0.55), 1.25, 50, 0, False, (0, 0, 0.16)),
        ('04_perspectiva_spate', None, (-0.75, 1.0, 0.5), 1.25, 50, 0, False, (0, 0, 0.16)),
        ('05_interior_fara_capac', None, (0.35, -0.75, 0.95), 1.05, 45, 0, True, (0, 0, 0.17)),
        ('06_explodat', 1.25, (1, -1, 0.75), 4.0, None, 1, False, (0, 0, 0.40)),
        ('07_vedere_fata', 0.62, (0, -1, 0), 3.0, None, 0, False, (0, 0, 0.18)),
        ('08_vedere_sus', 0.62, (0, -0.0001, 1), 3.0, None, 0, False, (0, 0, 0.18)),
        ('09_vedere_lateral_dreapta', 0.62, (1, 0, 0), 3.0, None, 0, False, (0, 0, 0.18)),
        ('10_detaliu_grila_ventilatie', None, (0.45, -1.0, 0.3), 0.36, 60, 0, False,
         ((WX - 21.0) * 0.001, -WZ * 0.001, 0.075)),
    ]
    only = [a.split('=', 1)[1].split(',') for a in argv if a.startswith('--views=')]
    for name, osc, dirn, dist, lens, ex, hide, tgt in views:
        if only and name[:2] not in only[0]:
            continue
        if osc:
            cd.type = 'ORTHO'
            cd.ortho_scale = osc
        else:
            cd.type = 'PERSP'
            cd.lens = lens
        look(cam, tgt, dirn, dist)
        set_explode(ex)
        for o in cover:
            o.hide_render = hide
        for o in oil:
            o.hide_render = bool(ex)
        p = os.path.join(rdir, name + '.png')
        SCN.render.filepath = p
        t = time.time()
        bpy.ops.render.render(write_still=True)
        composite_bg(p)
        log(f'render {name} {time.time() - t:.1f}s')
    set_explode(0)
    for o in cover:
        o.hide_render = False


if __name__ == '__main__':
    build_all()
    export()
    if RENDER:
        render_views()
    log('done')
