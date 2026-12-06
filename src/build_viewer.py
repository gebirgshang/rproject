"""Embed both model versions (Draco GLB) + their design data into viewer/index.html (opens straight from disk)."""
import base64, json, math, os, sys

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.dirname(here)
sys.path.insert(0, here)
import design  # noqa: E402


def f2(x, n=2):
    return f'{x:.{n}f}'.replace('.', ',')


def vdata(ver):
    P = design.get(ver)
    g1, g2 = P['G1'], P['G2']
    s = P['SPEC']
    cap_out = P['BOSS_FACE'] + P['CAP_T']
    cmp = dict(P=s['P'], n1=s['n1'], n2=s['n2'], T1=s['T1'], T2=s['T2'], u=s['u'], ureal=f2(P['Z2'] / P['Z1'], 3),
               aw=s['aw'], z=f"{P['Z1']} / {P['Z2']}", mn=f2(P['MN'], 1), beta=f2(math.degrees(P['BETA'])),
               x=f"{P['XN1']:+.2f} / {P['XN2']:+.4f}".replace('.', ','),
               b=f"{f2(P['B1'])} / {f2(P['B2'])}", d1=f2(g1['d']), d2=f2(g2['d']), da1=f2(2 * g1['ra']), da2=f2(2 * g2['ra']),
               df1=f2(2 * g1['rf']), df2=f2(2 * g2['rf']), L=f2(2 * P['FLX'], 1), W=f2(2 * P['FLZ'], 1), H=f2(P['TOP'], 1),
               shafts=f2(P['IN_END'] - P['OUT_END'], 1), YA=f2(P['YA'], 1), caps=f"Ø{2 * P['R_CAP_P']:.0f} / Ø{2 * P['R_CAP_G']:.0f}")
    return dict(
        label=P['label'], z1=P['Z1'], z2=P['Z2'], spec=s,
        renders='../renders/' if ver == 'v1' else '../v2/renders/',
        dims=dict(YA=P['YA'], X1=P['X1'], X2=P['X2'], FLX=P['FLX'], FLZ=P['FLZ'], TOP=P['TOP'], IN_END=P['IN_END'],
                  CAP_OUT=cap_out, OUT_STEP=P['OUT_STEP'], OUT_END=P['OUT_END'], AW=P['AW']),
        cmp=cmp,
        cmpRows=[('P', 'P [kW]'), ('n1', 'n1 [rpm]'), ('n2', 'n2 [rpm]'), ('T1', 'T1 [N·m]'), ('T2', 'T2 [N·m]'),
                 ('u', 'u (given)'), ('ureal', 'u real z2/z1'), ('aw', 'aw [mm]'), ('z', 'z1 / z2'), ('mn', 'mn [mm]'),
                 ('beta', 'β [°]'), ('x', 'xn1 / xn2'), ('b', 'b1 / b2'), ('d1', 'd1'), ('d2', 'd2'), ('da1', 'da1'),
                 ('da2', 'da2'), ('df1', 'df1'), ('df2', 'df2'), ('L', 'Base length'), ('W', 'Base width'),
                 ('H', 'Height'), ('YA', 'Axis height'), ('shafts', 'Shaft end to end'), ('caps', 'Caps Ø pin./gear')])


# default: v2 only (published project); --both embeds v1 + v2 with the comparison modes
versions = ('v1', 'v2') if '--both' in sys.argv else ('v2',)
vers = {v: vdata(v) for v in versions}
if versions == ('v2',):
    vers['v2']['renders'] = '../v2/renders/'
tpl = open(os.path.join(here, 'viewer_template.html'), encoding='utf-8').read()
glb1 = os.path.join(root, 'model', 'reductor_RC-00.glb')
glb2 = os.path.join(root, 'v2', 'model', 'reductor_RC-00_v2.glb')
title = ('RC-00 v2 · Reductor cilindric cu o treaptă · 3D viewer' if len(vers) == 1
         else 'RC-00 · Reductor cilindric cu o treaptă · v1 / v2 3D viewer')
html = (tpl.replace('__VERS_JSON__', json.dumps(vers, ensure_ascii=False)).replace('__TITLE__', title)
        .replace('__MODEL_V1__', base64.b64encode(open(glb1, 'rb').read()).decode('ascii') if 'v1' in vers else '')
        .replace('__MODEL_V2__', base64.b64encode(open(glb2, 'rb').read()).decode('ascii')))
out = os.path.join(root, 'viewer', 'index.html')
with open(out, 'w', encoding='utf-8', newline='\n') as fh:
    fh.write(html)
print(out, os.path.getsize(out) // 1024, 'KB')
