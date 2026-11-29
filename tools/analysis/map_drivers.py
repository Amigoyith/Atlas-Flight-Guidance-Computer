"""Generate the Atlas driver map: every public function, header link and caller.

Reads App/<layer folder>/atlas_*.h|.c (plus Core/Src for start-up callers) and writes a
self-contained HTML page from driver_map_template.html.

Usage: python tools/analysis/map_drivers.py [output.html]   (default build/driver_map.html)
"""
import json, re, sys
from pathlib import Path

root = Path(__file__).resolve().parents[2]
out = Path(sys.argv[1]) if len(sys.argv) > 1 else root / 'build/driver_map.html'
template = Path(__file__).with_name('driver_map_template.html')

FOLDER_LAYER = {  # App folder -> layer, lowest first
    'common': 'common', 'drivers/transport': 'transport', 'drivers/sensors': 'sensor',
    'drivers/peripherals': 'peripheral', 'platform': 'platform', 'link': 'link',
    'control': 'control', 'flight': 'flight', 'bench': 'bench',
}
ORDER = list(FOLDER_LAYER.values())
files = {}
for folder in FOLDER_LAYER:
    for p in sorted((root / 'App' / folder).glob('atlas_*.[ch]')):
        files.setdefault(p.stem[len('atlas_'):], {})[p.suffix] = p
LAYERS = {l: sorted(k for k, f in files.items() if FOLDER_LAYER[next(iter(f.values())).parent.relative_to(root / 'App').as_posix()] == l) for l in ORDER}
layer_of = {m: l for l, ms in LAYERS.items() for m in ms}

def strip(text):
    """Remove comments and string/char literals, keep newlines."""
    text = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group().count('\n'), text, flags=re.S)
    text = re.sub(r'//[^\n]*', '', text)
    text = re.sub(r'"(?:\\.|[^"\\\n])*"', '""', text)
    return re.sub(r"'(?:\\.|[^'\\\n])+'", "' '", text)

def file_brief(text):
    m = re.search(r'@brief\s+(.*?)(?:\n\s*\*\s*\n|\*/)', text, re.S)
    return re.sub(r'\s*\n\s*\*\s*', ' ', m.group(1)).strip() if m else ''

def prototypes(text):
    """Public prototypes in a header with their doxygen brief."""
    res = []
    pat = re.compile(r'(/\*\*(?:(?!\*/).)*\*/)?\s*((?:[A-Za-z_][\w\s\*]*?)\b(Atlas[A-Za-z0-9]+_\w+)\s*\(([^;{}()]*(?:\([^)]*\)[^;{}()]*)*)\)\s*;)', re.S)
    for m in pat.finditer(text):
        doc, sig, name = m.group(1) or '', m.group(2), m.group(3)
        if sig.strip().startswith(('typedef', 'return', '#')): continue
        b = re.search(r'@brief\s+(.*?)(?=@\w|\*/)', doc, re.S)
        brief = re.sub(r'\s*\n\s*\*?\s*', ' ', b.group(1)).strip() if b else ''
        res.append(dict(name=name, sig=re.sub(r'\s+', ' ', sig).strip(), brief=brief))
    return res

def functions(text):
    """Function definitions in a .c file: name -> (static, body)."""
    s = strip(text); res = {}; depth = 0; i = 0; last = 0
    while i < len(s):
        c = s[i]
        if c == '{':
            if depth == 0:
                head = s[last:i]
                m = re.search(r'\b([A-Za-z_]\w*)\s*\(([^()]*(?:\([^()]*\)[^()]*)*)\)\s*$', head)
                if m and m.group(1) not in ('if', 'for', 'while', 'switch', 'sizeof'):
                    start = i; d = 0
                    while i < len(s):
                        if s[i] == '{': d += 1
                        elif s[i] == '}':
                            d -= 1
                            if d == 0: break
                        i += 1
                    res[m.group(1)] = (bool(re.search(r'\bstatic\b', head.splitlines()[-1] if head.strip() else head) or re.search(r'\bstatic\b[^;]*$', head)), s[start:i])
                    last = i + 1; i += 1; continue
            depth += 1
        elif c == '}': depth -= 1; last = i + 1
        elif c == ';' and depth == 0: last = i + 1
        i += 1
    return res

mods = {}
for key, f in sorted(files.items()):
    if '.h' not in f: continue
    h = f['.h']
    t = h.read_text(encoding='utf-8', errors='replace')
    mods[key] = dict(key=key, header=h.relative_to(root).as_posix(), source=None, brief=file_brief(t),
                     layer=layer_of[key], includes=sorted({x for x in re.findall(r'#include\s+"atlas_(\w+)\.h"', t) if x != key}),
                     src_includes=[], functions=prototypes(t))

public = {f['name']: k for k, m in mods.items() for f in m['functions']}
calls = {}      # public function -> set of external calls (Atlas public + HAL)
callers = {}    # public function -> list of (caller function, module)
for c in sorted(f['.c'] for f in files.values() if '.c' in f) + sorted((root / 'Core/Src').glob('*.c')):
    key = c.stem[len('atlas_'):] if c.stem.startswith('atlas_') else 'core/' + c.stem
    t = c.read_text(encoding='utf-8', errors='replace')
    if key in mods:
        mods[key]['source'] = c.relative_to(root).as_posix()
        mods[key]['src_includes'] = sorted({x for x in re.findall(r'#include\s+"atlas_(\w+)\.h"', t) if x != key})
    fns = functions(t)
    direct = {n: set(re.findall(r'\b((?:Atlas[A-Za-z0-9]+_|HAL_)\w+)\s*\(', body)) | {x for x in re.findall(r'\b([a-z_]\w*)\s*\(', body) if x in fns}
              for n, (_, body) in fns.items()}
    for n in fns:
        seen, stack, ext = {n}, [n], set()
        while stack:
            for x in direct[stack.pop()]:
                if x in fns and x not in seen and not x.startswith(('Atlas', 'HAL_')): seen.add(x); stack.append(x)
                elif x.startswith(('Atlas', 'HAL_')) and x != n: ext.add(x)
        if n in public and public[n] == key: calls[n] = ext
        for x in direct[n]:
            if x in public and public[x] != key:
                callers.setdefault(x, []).append(dict(func=n, module=key))
for m in mods.values():
    for f in m['functions']:
        ext = calls.get(f['name'], set())
        f['calls'] = sorted(x for x in ext if x in public)
        f['hal'] = sorted(x for x in ext if x.startswith('HAL_'))
        f['callers'] = sorted({(c['module'], c['func']) for c in callers.get(f['name'], [])})
        f['callers'] = [dict(module=a, func=b) for a, b in f['callers']]
rank = lambda k: ORDER.index(mods[k]['layer']) if k in mods else 99
APP = ('link', 'control', 'flight', 'bench')  # application layers may use each other
def closure(k, seen=None):
    seen = set() if seen is None else seen
    for x in mods.get(k, {}).get('includes', []):
        if x not in seen: seen.add(x); closure(x, seen)
    return seen
for k, m in mods.items():
    m['pulls_in'] = sorted(closure(k))
    m['upward'] = [x for x in m['includes'] if rank(x) > rank(k) and not (m['layer'] in APP and mods[x]['layer'] in APP)]
    m['included_by'] = sorted(o for o, om in mods.items() if k in om['includes'])
    m['src_included_by'] = sorted(o for o, om in mods.items() if k in om['src_includes'])
data = json.dumps(dict(modules=mods, layers=LAYERS, order=ORDER), separators=(',', ':')).replace('</', '<\/')
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(template.read_text(encoding='utf-8').replace('__DATA__', data), encoding='utf-8')
print(out, '-', len(mods), 'modules', sum(len(m['functions']) for m in mods.values()), 'functions',
      sum(len(f['callers']) for m in mods.values() for f in m['functions']), 'caller links')
