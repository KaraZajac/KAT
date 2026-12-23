#!/usr/bin/env python3
"""Writes the data kat.karazajac.io's pages are built from, into docs/data/.

  protocols.json  KAT's own facts about every protocol (name, make, coding, RF, timing, bits,
                  encoder). A cargo test of kat-core writes it from the decoders: src/protocols/site_data.rs.
  captures.json   The recordings in IMPORTS: what each file is (type, frequency, preset, length),
                  the car its name gives (year, make, model) and what KAT reads from it. From the
                  files' headers and kat-core's pinned lists testdata/imports_decodes.txt,
                  testdata/imports_more_decodes.txt and testdata/imports_iq_decodes.txt.

IQ captures are kept zipped, in an `iq/` folder of a make (IMPORTS/<make>/iq/<name>.zip): one IQ
file inside (.cs8, .cu8, .cs16, .cf32 or a PortaPack .C8/.C16), with its centre frequency and sample
rate in its name (`…_433920000Hz_2000000sps.cs8`) or in a PortaPack .TXT beside it. Their pinned list
is written by this script from the release binary, run with an empty HOME so that no keys of the
machine's own keystore are used:

    cargo build --release && python3 scripts/site_data.py --iq-decodes

Run it from the repository root on the tree that is published, after the pinned lists were
regenerated:

    python3 scripts/site_data.py              # both files
    python3 scripts/site_data.py --captures   # captures.json only (no cargo)

docs/build.mjs reads only docs/, so the site builds without the rest of the repository.
"""
import collections, json, os, re, shutil, subprocess, sys, tempfile, zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, 'docs', 'data')
IMPORTS = os.path.join(ROOT, 'IMPORTS')
# kat-core, the library with KAT's decoders: its checkout beside this one, or where KAT_CORE says. Check out
# the version Cargo.toml names, so that the site says what KAT does.
CORE = os.environ.get('KAT_CORE') or os.path.join(os.path.dirname(ROOT), 'kat-core')
if not os.path.isfile(os.path.join(CORE, 'src', 'protocols', 'info.rs')):
    sys.exit('kat-core is not at %s: clone https://github.com/KaraZajac/kat-core there, or set KAT_CORE' % CORE)


def version(folder):
    """The package version in a Cargo.toml."""
    return re.search(r'(?m)^version = "([^"]+)"', open(os.path.join(folder, 'Cargo.toml'), encoding='utf-8').read()).group(1)


PRESETS = {
    'FuriHalSubGhzPresetOok650Async': 'AM650',
    'FuriHalSubGhzPresetOok270Async': 'AM270',
    'FuriHalSubGhzPreset2FSKDev238Async': 'FM238',
    'FuriHalSubGhzPreset2FSKDev476Async': 'FM476',
    'FuriHalSubGhzPresetCustom': 'Custom',
}
XTAL = 26_000_000  # the CC1101's crystal on a Flipper Zero
# IQ file kinds KAT opens: format name and bytes per complex sample.
IQ_EXT = {'.cs8': ('cs8', 2), '.cu8': ('cu8', 2), '.c8': ('C8', 2), '.cs16': ('cs16', 4), '.c16': ('C16', 4), '.cf32': ('cf32', 8)}
PINNED = ('imports_decodes.txt', 'imports_more_decodes.txt', 'imports_iq_decodes.txt')


# ---- the car a file name gives: <year>_<make>_<model>_<what was pressed> ----
# Spellings in file names that are not a make's own token in docs/data/taxonomy.json.
MAKE_ALIAS = {'chevy': 'Chevrolet', 'cadilla': 'Cadillac', 'volkswagen': 'VW', 'mercedes': 'Mercedes-Benz',
              'citroen': 'Citroën', 'mitsh': 'Mitsubishi', 'subaro': 'Subaru', 'hyun': 'Hyundai', 'hyunai': 'Hyundai',
              'merc': 'Mercedes-Benz', 'nisssan': 'Nissan'}
# A model named without its make ("2008_focus_lock", "giulietta_open", "tundra19_lock"): make, model, and the year a
# word carries. Only words that name one car; a recording whose name says less keeps what it says.
MODEL_ONLY = {'focus': ('Ford', 'Focus'), 'giulietta': ('Alfa Romeo', 'Giulietta'), 'tundra19': ('Toyota', 'Tundra', '2019'),
              'passat': ('VW', 'Passat'), 'passatb6': ('VW', 'Passat B6'), 'golf4': ('VW', 'Golf IV'),
              'lambo': ('Lamborghini', None), 'rx8': ('Mazda', 'RX-8'), 'skyline': ('Nissan', 'Skyline'),
              'kangoo': ('Renault', 'Kangoo'), 'hondacivic': ('Honda', 'Civic'), 'bmwe60': ('BMW', 'E60'),
              'forte': ('Kia', 'Forte'), 'tucson2': ('Hyundai', 'Tucson'), 'panda': ('Fiat', 'Panda'),
              'touareg': ('VW', 'Touareg'), 'touareglock': ('VW', 'Touareg'),
              'pt': ('Chrysler', 'PT Cruiser', '2006')}   # pt_lck100 …: the 2006 PT Cruiser fob (docs/chrysler_v0.md)
# Makes whose models are numbers (Peugeot 208).
NUMBER_MODELS = {'Peugeot', 'BMW', 'Mazda'}
# Words that end a model: what was pressed, how it was recorded, who made the remote.
NOT_MODEL = re.compile(r'''^(?:
    (?:lock|unlock|unlk|lck|ulk|trunk|trk|boot|panic|open|close|closed|start|remote|key|keys|keyfob|fob|button|btn
      |hold|held|long|short|raw|all|test|new|old|press|presses|signal|frames?|doors?|hatch|tailgate|apertura|keysis
      |oem|orig|original|aftermarket|clone|copy|spare|working|clean|possibly|damaged|full|only|late|early|model
      |type|random|unknown|great|kot|korea|dxl|roundtrip|invalid|chk|xhorse|kd|keydiy|visteon|seed|vag|gm|fts
      |au|us|eu|uk|sk|hv|one|two|three|four|five|quantum|artefact|breeky|ute|silca|bcm|fbs)\d*
  | ts\d{3}                                                                # a remote's type (Suzuki TS002)
  | (?:l|u|t|p|rs|sd|ul|lu|tr|cl|op|lk|ls|ll|pl|ps|tl|ts|us|ua)\d? | [ars]       # presses: l2, u2, rs2, sd2 …
  | [lutpa]{4,}                                                            # press sequences: lulu, lllluuuu…
  | x\d+ | \d+x\w* | \d+[a-z]+\w* | \d{2,} | v\d+ | f\d                     # counts, frequencies, protocol names
  | [0-9a-f]{8}                                                             # a serial
  | (?:fm|am|ook|fsk|2fsk)\d* | \d*mhz
)$''', re.X)
MODEL_NAME = {'cr v': 'CR-V', 'crv': 'CR-V', 'hrv': 'HR-V', 'carnval': 'Carnival', 'frotier': 'Frontier',
              'lacross': 'LaCrosse', 'pasat': 'Passat', 'trail blazer': 'Trailblazer', 'pt cruiser': 'PT Cruiser',
              'nx200t': 'NX 200t', 'is300': 'IS 300', 'gle350': 'GLE 350', 'zafira sri': 'Zafira SRi',
              'wrx impreza': 'WRX Impreza', 'rav4': 'RAV4', 'g90': 'G90', 'gv80': 'GV80', 'ev6': 'EV6',
              'c max': 'C-Max', 'ka': 'Ka', 'santafe': 'Santa Fe', 'santa fe': 'Santa Fe', 'cx50': 'CX-50', 'rx8': 'RX-8',
              'symbol thalia': 'Symbol (Thalia)'}


def car_makes():
    t = json.load(open(os.path.join(DATA, 'taxonomy.json'), encoding='utf-8'))
    makes = {}
    for g in t['groups']:
        if g['slug'] in ('alarms', 'chips'):
            continue
        for tok in g.get('tokens') or []:
            makes[tuple(re.sub(r'[^a-z0-9]+', ' ', tok.lower()).split())] = tok
    for k, v in MAKE_ALIAS.items():
        makes[(k,)] = v
    return makes


def car_of(stem, makes):
    """{year, make, model} from a file name in the library's style, as far as the name says them."""
    toks = re.sub(r'[^a-z0-9]+', '_', stem.lower()).strip('_').split('_')
    i, years = 0, []
    while i < len(toks) and len(years) < 2 and re.fullmatch(r'(19|20)\d\d', toks[i]):
        years.append(toks[i]); i += 1
    # A two-digit year run into the make: "25mazda_cx50" is a 2025 Mazda.
    m = re.fullmatch(r'([0-3]\d)([a-z]+)', toks[i]) if not years and i < len(toks) else None
    if m and (m.group(2),) in makes:
        years.append('20' + m.group(1)); toks[i] = m.group(2)
    # A model named without its make, after nothing but words that say how the file was made ("raw_panda_open").
    j = i
    while j < len(toks) and toks[j] not in MODEL_ONLY and NOT_MODEL.match(toks[j]) and not (toks[j],) in makes:
        j += 1
    if j < len(toks) and toks[j] in MODEL_ONLY:
        make, model, *year = MODEL_ONLY[toks[j]]
        out = {'year': '–'.join(years or year)} if (years or year) else {}
        out['make'] = make
        if model:
            nxt = toks[j + 1] if j + 1 < len(toks) else ''
            out['model'] = f'{model} {nxt.upper()}' if re.fullmatch(r'b\d', nxt) and ' ' not in model else model   # Passat B5
        return out
    found = []                                     # the makes named one after another
    j = i
    while j < len(toks) and len(found) < 3:
        two, one = tuple(toks[j:j + 2]), (toks[j],)
        if two in makes: found.append(makes[two]); j += 2
        elif one in makes: found.append(makes[one]); j += 1
        elif not found and j == i and j + 1 < len(toks): j += 1   # one word before the make ("36_audiovox")
        else: break
    out = {}
    if years:
        out['year'] = '–'.join(years)
    if not found:
        return out
    if len(found) > 2:                             # a remote of the group: no one model
        out['make'] = ' / '.join(found)
        return out
    out['make'] = found[-1]                        # "toyota_lexus_nx200t" is a Lexus
    model = []
    for t in toks[j:]:
        if re.fullmatch(r'\d', t) and len(model) == 1:      # Polo 5, Atto 3
            model.append(t); continue
        if not model and re.fullmatch(r'\d{3}', t) and out['make'] in NUMBER_MODELS:
            model.append(t); break                           # Peugeot 208: the number is the model
        if not model and re.fullmatch(r'\d+', t):
            break
        if NOT_MODEL.match(t) or re.fullmatch(r'(19|20)\d\d', t) or (model and len(model) >= 2):
            break
        model.append(t)
    if model:
        m = ' '.join(model)
        out['model'] = MODEL_NAME.get(m) or ' '.join(MODEL_NAME.get(w) or (w.upper() if len(w) <= 3 or re.search(r'\d', w) else w.capitalize()) for w in model)
    else:
        # A protocol's name first and the car after it ("audi_v1_touareg"): the car is the one the later word names.
        later = next((MODEL_ONLY[t] for t in toks[j:] if t in MODEL_ONLY), None)
        if later and later[1]:
            out['make'], out['model'] = later[0], later[1]
    return out


def custom_preset(data):
    """What a `Custom_preset_data` register list sets: keying, deviation, data rate."""
    try:
        b = [int(x, 16) for x in data.split()]
    except ValueError:
        return None
    reg = {}
    for i in range(0, len(b) - 1, 2):
        if b[i] == 0 and b[i + 1] == 0:
            break
        reg[b[i]] = b[i + 1]
    out = {}
    if 0x12 in reg:
        out['keying'] = {0: '2-FSK', 1: 'GFSK', 3: 'OOK', 4: '4-FSK', 7: 'MSK'}.get((reg[0x12] >> 4) & 7, '?')
    if 0x15 in reg and out.get('keying') not in ('OOK', None):
        e, m = (reg[0x15] >> 4) & 7, reg[0x15] & 7
        out['deviation_hz'] = round(XTAL / 2 ** 17 * (8 + m) * 2 ** e)
    if 0x10 in reg and 0x11 in reg:
        out['baud'] = round((256 + reg[0x11]) * 2 ** (reg[0x10] & 15) / 2 ** 28 * XTAL)
        # channel filter bandwidth
        e, m = (reg[0x10] >> 6) & 3, (reg[0x10] >> 4) & 3
        out['bandwidth_hz'] = round(XTAL / (8 * (4 + m) * 2 ** e))
    return out or None


def header(path):
    """The fields of a .sub file's head, and the length of its RAW data."""
    h, us, pulses = {}, 0, 0
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            k, sep, v = line.partition(':')
            if not sep:
                continue
            k, v = k.strip(), v.strip()
            if k == 'RAW_Data':
                for tok in v.split():
                    try:
                        us += abs(int(tok)); pulses += 1
                    except ValueError:
                        pass
            elif k not in h and len(h) < 40:
                h[k] = v
    return h, us, pulses


def pinned():
    """What KAT reads from each file: {path: {protocol: {...}}} from the two pinned lists."""
    reads = collections.defaultdict(dict)
    seen = set()
    notes = {}

    def entry(path, proto):
        return reads[path].setdefault(proto, {'protocol': proto, 'frames': 0, 'codes': set(), 'serials': collections.Counter(),
                                              'buttons': collections.Counter(), 'crc_ok': 0, 'encodable': 0})

    for name in PINNED:
        if not os.path.exists(os.path.join(CORE, 'testdata', name)):
            continue
        for line in open(os.path.join(CORE, 'testdata', name), encoding='utf-8'):
            f = [x.strip() for x in line.rstrip('\n').split(' | ')]
            if len(f) < 2:
                continue
            path = f[0]; seen.add(path)
            rest = f[2:] if re.fullmatch(r'\d*', f[1]) or f[1] == '-' else f[1:]
            if rest and rest[0] == 'key':
                rest = rest[1:]
            if not rest or rest[0] == '(none)':
                continue
            if rest[0].startswith(('ERR', 'refused:')):                  # not a decode: why there is none
                notes[path] = rest[0][4:] if rest[0].startswith('ERR ') else rest[0][len('refused: '):]
                continue
            e = entry(path, rest[0])
            if len(rest) >= 3 and re.fullmatch(r'x\d+', rest[1]):       # "x50 | 20 distinct | fnv=…"
                e['frames'] += int(rest[1][1:])
                m = re.match(r'(\d+) distinct', rest[2])
                e['distinct'] = int(m.group(1)) if m else None
            else:                                                        # one line per frame
                e['frames'] += 1
                d = rest[1] if len(rest) > 1 else ''
                m = re.search(r'data=(\S+)', d)
                if m: e['codes'].add((m.group(1), (re.search(r'extra=(\S+)', d) or [None, ''])[1]))
                m = re.search(r'\bsn=(\S+)', d)
                if m and m.group(1) != '-': e['serials'][m.group(1)] += 1
                m = re.search(r'\bbtn=(\S+)', d)
                if m and m.group(1) != '-': e['buttons'][m.group(1)] += 1
                if re.search(r'\bcrc=1\b', d): e['crc_ok'] += 1
                if re.search(r'\btx=1\b', d): e['encodable'] += 1
    out = {}
    for path, by in reads.items():
        rows = []
        for e in by.values():
            row = {'protocol': e['protocol'], 'frames': e['frames']}
            if e.get('distinct') is not None:
                row['distinct'] = e['distinct']
            elif e['codes']:
                row['distinct'] = len(e['codes'])
            if e['serials']:
                row['serials'] = len(e['serials'])
                row['serial'] = e['serials'].most_common(1)[0][0]
            if e['buttons']:
                row['buttons'] = sorted(e['buttons'], key=lambda b: (len(b), b))[:8]
            if e['crc_ok']:
                row['crc_ok'] = e['crc_ok']
            if e['encodable']:
                row['encodable'] = True
            rows.append(row)
        out[path] = sorted(rows, key=lambda r: -r['frames'])
    return out, seen, notes


def library_files():
    """The files of the recording library, as IMPORTS/<path>. IMPORTS is the KAT-Recordings submodule: its own git
    says what is in it (only what is committed there)."""
    files = []
    if os.path.exists(os.path.join(IMPORTS, '.git')):
        git = subprocess.run(['git', '-C', IMPORTS, 'ls-files', '-z'], capture_output=True, check=True)
        files = ['IMPORTS/' + f for f in git.stdout.decode().split('\0') if f]
    else:   # an export without git: every file is
        files = [os.path.relpath(os.path.join(d, f), ROOT).replace(os.sep, '/') for d, _, fs in os.walk(IMPORTS) for f in fs]
    if not any(f.endswith('.sub') for f in files):
        sys.exit('IMPORTS holds no recordings: check out the submodule (git submodule update --init)')
    return files


def is_iq(rel):
    return rel.lower().endswith('.zip') and '/iq/' in rel


def iq_member(z):
    """The IQ file in a zip of the library, and the PortaPack .TXT beside it if there is one."""
    iq = [i for i in z.infolist() if os.path.splitext(i.filename)[1].lower() in IQ_EXT]
    if len(iq) != 1:
        raise ValueError('a zip of the library holds one IQ file, not %d' % len(iq))
    stem = os.path.splitext(iq[0].filename)[0].lower()
    side = [i for i in z.infolist() if i.filename.lower() == stem + '.txt']
    return iq[0], (side[0] if side else None)


def iq_info(path):
    """What an IQ capture is: the file in the zip, its format, centre frequency, sample rate and length."""
    with zipfile.ZipFile(path) as z:
        i, side = iq_member(z)
        fmt, width = IQ_EXT[os.path.splitext(i.filename)[1].lower()]
        out = {'inner': os.path.basename(i.filename), 'format': fmt, 'raw_bytes': i.file_size}
        if side:
            for line in z.read(side).decode('utf-8', 'replace').splitlines():
                k, _, v = line.partition('=')
                if k.strip() == 'center_frequency' and v.strip():
                    out['frequency'] = int(float(v))
                elif k.strip() == 'sample_rate' and v.strip():
                    out['sample_rate'] = int(float(v))
    for tok in re.split(r'[_ ,\-]', os.path.splitext(out['inner'])[0]):    # …_433920000Hz_2000000sps
        m = re.fullmatch(r'(\d+)hz', tok, re.I)
        if m and 'frequency' not in out:
            out['frequency'] = int(m.group(1))
        m = re.fullmatch(r'(\d+)sps', tok, re.I)
        if m and 'sample_rate' not in out:
            out['sample_rate'] = int(m.group(1))
    if out.get('sample_rate'):
        out['seconds'] = round(out['raw_bytes'] / width / out['sample_rate'], 2)
    return out


def iq_decodes():
    """kat-core's testdata/imports_iq_decodes.txt: every frame KAT's release binary reads from each IQ capture,
    one line per frame as in the other pinned lists. Run with an empty HOME: no keys of this
    machine's own keystore are used, only those KAT carries."""
    kat = os.path.join(ROOT, 'target', 'release', 'kat')
    if not os.access(kat, os.X_OK):
        sys.exit('build the release binary first: cargo build --release')
    lines = []
    with tempfile.TemporaryDirectory() as tmp:
        env = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'), 'HOME': os.path.join(tmp, 'home'),
               'XDG_CONFIG_HOME': os.path.join(tmp, 'home', '.config'), 'LANG': 'C.UTF-8'}
        os.makedirs(env['XDG_CONFIG_HOME'])
        for rel in sorted(f for f in library_files() if is_iq(f)):
            path = rel[len('IMPORTS/'):]
            work = os.path.join(tmp, 'iq')
            os.makedirs(work)
            with zipfile.ZipFile(os.path.join(ROOT, rel)) as z:
                members = [m for m in iq_member(z) if m]
                for m in members:
                    with z.open(m) as src, open(os.path.join(work, os.path.basename(m.filename)), 'wb') as dst:
                        shutil.copyfileobj(src, dst, 1 << 20)
            iq = os.path.join(work, os.path.basename(members[0].filename))
            out = subprocess.run([kat, '--decode', iq], capture_output=True, text=True, env=env, cwd=tmp)
            n = 0
            for line in out.stdout.splitlines():
                f = [x.strip() for x in line.split(' | ')]
                # <file> | <Hz> | <modulation> | <protocol> | x<N> | <frame>
                if len(f) >= 6 and f[0] == iq and re.fullmatch(r'x\d+', f[4]):
                    for _ in range(int(f[4][1:])):
                        lines.append(' | '.join([path, f[1], f[3], f[5]])); n += 1
            if not n:
                lines.append(f'{path} | - | (none)')
            print(f'{path}: {n} frames')
            shutil.rmtree(work)
    with open(os.path.join(CORE, 'testdata', 'imports_iq_decodes.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')


def captures(key_names=None):
    files = library_files()
    reads, pinned_paths, notes = pinned()
    makes = car_makes()
    rows = []
    for rel in sorted(f for f in files if is_iq(f)):
        path = rel[len('IMPORTS/'):]
        row = {'path': path, 'folder': path.split('/')[0], 'more': False, 'bytes': os.path.getsize(os.path.join(ROOT, rel)), 'type': 'iq'}
        row.update(iq_info(os.path.join(ROOT, rel)))
        row.update(car_of(os.path.splitext(os.path.basename(path))[0], makes))
        row['reads'] = reads.get(path, [])
        row['pinned'] = path in pinned_paths
        rows.append(row)
    for rel in sorted(f for f in files if f.lower().endswith('.sub')):
        path = rel[len('IMPORTS/'):]
        h, us, pulses = header(os.path.join(ROOT, rel))
        kind = 'raw' if 'RAW' in h.get('Filetype', '') or h.get('Protocol') == 'RAW' else ('key' if 'Key' in h.get('Filetype', '') else 'other')
        if not h.get('Filetype') and pulses:
            kind = 'raw'
        row = {'path': path, 'folder': path.split('/')[0], 'more': '/more/' in '/' + path, 'bytes': os.path.getsize(os.path.join(ROOT, rel)), 'type': kind}
        row.update(car_of(os.path.splitext(os.path.basename(path))[0], makes))
        try:
            row['frequency'] = int(h['Frequency'])
        except (KeyError, ValueError):
            pass
        p = h.get('Preset')
        if p:
            row['preset'] = PRESETS.get(p, p)
            if row['preset'] == 'Custom':
                c = custom_preset(h.get('Custom_preset_data', ''))
                if c: row['custom'] = c
        if kind == 'key' and h.get('Protocol'):
            row['key_protocol'] = h['Protocol']
            if h.get('Bit'): row['key_bits'] = h['Bit']
        if pulses:
            row['pulses'] = pulses
            row['seconds'] = round(us / 1e6, 2)
        row['reads'] = reads.get(path, [])
        if path in notes:
            row['note'] = notes[path]
        # The first pinned list is of RAW files; a key file is read by the decoder its name loads with.
        if kind == 'key' and not row['reads'] and row.get('note', '').startswith('No RAW_Data'):
            del row['note']
            if key_names and row.get('key_protocol') in key_names:
                row['reads'] = [{'protocol': key_names[row['key_protocol']], 'frames': 1, 'key': True}]
        row['pinned'] = path in pinned_paths
        rows.append(row)
    rows.sort(key=lambda r: r['path'])
    missing = [r['path'] for r in rows if not r['pinned']]
    if missing:
        print('not in the pinned lists (%d):' % len(missing), *missing[:8], sep='\n  ')
    doc = {'repo': 'https://github.com/KaraZajac/KAT-Recordings', 'branch': 'main', 'folder': 'IMPORTS', 'captures': rows}
    os.makedirs(DATA, exist_ok=True)
    with open(os.path.join(DATA, 'captures.json'), 'w', encoding='utf-8') as f:
        json.dump(doc, f, ensure_ascii=False, indent=1, sort_keys=True); f.write('\n')
    read = sum(1 for r in rows if r['reads'])
    print('captures.json: %d files (%d IQ), %d read, %d protocols seen, %.1f MB' % (
        len(rows), sum(1 for r in rows if r['type'] == 'iq'), read, len({x['protocol'] for r in rows for x in r['reads']}),
        sum(r['bytes'] for r in rows) / 1e6))


def modules():
    """The module of each entry of `info::ALL`, in its order, and the docs page of each module."""
    info = open(os.path.join(CORE, 'src', 'protocols', 'info.rs'), encoding='utf-8').read()
    a = info.index('pub static ALL')
    order = [m.replace('::', '/') for m in re.findall(r'&super::([\w:]+)::\w+,', info[a:info.index('];', a)])]
    pages = {}
    docs = os.path.join(ROOT, 'docs')
    for f in sorted(os.listdir(docs)):
        if not f.endswith('.md'):
            continue
        head = open(os.path.join(docs, f), encoding='utf-8').read(3000)
        m = re.search(r'\*\*Rust module[^\n]*', head)
        for mod in re.findall(r'src/protocols/([\w/]+)\.rs', m.group(0) if m else ''):
            pages.setdefault(mod, f[:-3])          # the first page that names a module is its page
    return order, pages


def protocols():
    out = os.path.join(DATA, 'protocols.json')
    os.makedirs(DATA, exist_ok=True)
    env = dict(os.environ, KAT_SITE_DATA=out)
    subprocess.run(['cargo', 'test', '--locked', '--lib', 'site_data', '--', '--ignored', '--exact',
                    'protocols::site_data::site_data'], cwd=CORE, env=env, check=True)
    d = json.load(open(out, encoding='utf-8'))
    d['core'], d['version'] = version(CORE), version(ROOT)
    order, pages = modules()
    assert len(order) == len(d['protocols']), (len(order), len(d['protocols']))
    docs = os.path.join(ROOT, 'docs')
    nopage, other = [], []
    for p, mod in zip(d['protocols'], order):
        p['module'] = mod
        base = mod.split('/')[-1]
        core_page = p.get('page')
        p['page'] = pages.get(mod) or pages.get(base) or (base if os.path.isfile(os.path.join(docs, base + '.md')) else None)
        if not p['page']:
            nopage.append(p['name'])
        elif core_page and core_page != p['page']:
            other.append('%s: %s, not %s' % (p['name'], p['page'], core_page))
    # KAT-GUI links to a protocol's page by the name kat-core has for it (src/protocols/catalogue.rs).
    if other:
        sys.exit('kat-core names other pages than docs/ has:\n  ' + '\n  '.join(other))
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(d, f, ensure_ascii=False, indent=1, sort_keys=True); f.write('\n')
    print('protocols.json: KAT %s, %d entries, %d registered decoders; without a page: %s' % (
        d['version'], len(d['protocols']), d['decoders'], nopage or 'none'))
    return d


if __name__ == '__main__':
    if '--iq-decodes' in sys.argv[1:]:
        iq_decodes()
        sys.exit(0)
    if '--captures' in sys.argv[1:]:
        names = json.load(open(os.path.join(DATA, 'protocols.json'), encoding='utf-8')).get('key_names')
    else:
        names = protocols().get('key_names')
    captures(names)
