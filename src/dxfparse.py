"""Minimal DXF reader: returns sections -> list of entities (dict of group code lists)."""
import sys, json, collections

def read_pairs(path):
    with open(path, 'r', encoding='cp1252', errors='replace') as f:
        lines = f.read().splitlines()
    for i in range(0, len(lines) - 1, 2):
        yield int(lines[i].strip()), lines[i + 1]

def parse(path):
    pairs = list(read_pairs(path))
    sections = {}
    i = 0
    cur_sec = None
    ents = None
    while i < len(pairs):
        c, v = pairs[i]
        if c == 0 and v == 'SECTION':
            cur_sec = pairs[i + 1][1]
            ents = []
            sections[cur_sec] = ents
            i += 2
            continue
        if c == 0 and v == 'ENDSEC':
            cur_sec = None
            i += 1
            continue
        if cur_sec is None:
            i += 1
            continue
        if c == 0:
            ents.append({'type': v, 'g': []})
        elif ents:
            ents[-1]['g'].append((c, v))
        i += 1
    return sections

def gv(e, code, default=None, cast=float):
    for c, v in e['g']:
        if c == code:
            return cast(v) if cast else v
    return default

def gall(e, code, cast=float):
    return [cast(v) if cast else v for c, v in e['g'] if c == code]

if __name__ == '__main__':
    secs = parse(sys.argv[1])
    for k, v in secs.items():
        print(k, len(v))
    ents = secs['ENTITIES']
    cnt = collections.Counter((e['type'], gv(e, 8, cast=None)) for e in ents)
    for (t, l), n in sorted(cnt.items(), key=lambda x: -x[1]):
        print(f'{t:12s} {l!s:30s} {n}')
    # blocks
    blks = secs.get('BLOCKS', [])
    names = [gv(b, 2, cast=None) for b in blks if b['type'] == 'BLOCK']
    print('BLOCKS', names)
    ins = [(gv(e, 2, cast=None), gv(e, 10), gv(e, 20)) for e in ents if e['type'] == 'INSERT']
    print('INSERTS', ins[:50])
