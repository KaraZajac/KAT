#!/usr/bin/env python3
"""docs/data/ecu_files.json: the ECU tuning-file library of KAT-Dumps, by make and car, for the site.

KAT-Dumps (https://github.com/KaraZajac/KAT-Dumps) keeps the library in `ecu-files/<Make>/<car or ECU>/…`, with
`ecu-files/MANIFEST.tsv` giving every file's path, size, SHA-256 and where it was in the collection it came from.
This script reads a clone of it and writes one row per car or ECU, as the collections had them:

  - its make, its name, and the set it came in ("AUTO › ALFA", "new EDC16 files › Audi +") when a collection sorted
    its files by theme first: the row is then the car inside the set;
  - the collection it came from: the youyoukiller.free.fr mirror or the DUMPS archive;
  - its files: path inside the row, size, and kind (d: read or map, i: photo, n: note, o: other, p: an archive kept
    packed, as given);
  - the engine-ECU families (docs/data/ecu_catalog.json) its files belong to, file by file: from the file's names
    when they state one ("EDC16", "MED17.5", "SID803" …), else from the family string the ECU writes into its own
    software, the one named most often (Bosch MED17 software names EDC17 too); never from a size.

Usage, from the root of KAT:  python3 -I scripts/ecu_library.py <KAT-Dumps clone>
"""
import collections, csv, json, os, re, sys, unicodedata

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "docs", "data", "ecu_files.json")
CATALOG = os.path.join(ROOT, "docs", "data", "ecu_catalog.json")

# Sets of the DUMPS archive (its top-level entries other than makes) and how deep their cars sit in the library:
# <Make>/<set>/<make folder>/<car>, <Make>/<set>/<car>, <Make>/FILE MILLENIUM/<kind>/<make folder>/<car>.
BY_MAKE_FOLDER = {"4 ECU maps", "AUTO", "new EDC16 files"}
BY_CAR = {"1 Full BDM", "2 database", "3 Mappe benzina originali", "Corvette", "Range Rover"}
DEPTH = {**{s: 4 for s in BY_MAKE_FOLDER}, **{s: 3 for s in BY_CAR}, "FILE MILLENIUM": 5}

IMAGES = (".jpg", ".jpeg", ".png", ".bmp", ".gif", ".tif", ".tiff", ".webp")
NOTES = (".pdf", ".txt", ".rtf", ".doc", ".docx", ".htm", ".html", ".mht", ".xls", ".xlsx", ".csv", ".nfo", ".odt")
OTHER = (".dlcnt", ".lnk", ".url", ".exe", ".ini", ".db")
PACKED_MAGIC = (b"PK\x03\x04", b"PK\x05\x06", b"Rar!\x1a\x07", b"7z\xbc\xaf\x27\x1c")

# A family named in a file's names, or in the text inside it (ecu_catalog.json names; the more specific first).
TOKENS = [
    (r"EDC ?15", "Bosch EDC15"), (r"EDC ?16", "Bosch EDC16"), (r"EDC ?17", "Bosch EDC17"),
    (r"MED ?9|MED ?17|MEV ?17|MED ?1[57]\.", "Bosch MED9 / MED17 / MEV17"), (r"(?<![A-Z0-9])ME ?7(?:\.\d)", "Bosch ME7"),
    (r"SID ?80\d", "Siemens/Continental SID80x"), (r"SID ?30\d", "Siemens/Continental SID30x"),
    (r"(?<![A-Z0-9])PPD ?[12](?:\.\d)?", "Siemens/Continental PPD1.x / 2.x"),
    (r"PCR ?2(?:\.\d)?|SIMOS ?PCR", "Continental Simos PCR2.x"),
    (r"(?<![A-Z0-9])MJD ?[68]", "Magneti Marelli MJD (MultiJet)"), (r"(?<![A-Z0-9])IAW ?[0-9][0-9A-Z]", "Magneti Marelli IAW (petrol)"),
    (r"DCM ?3\.\d", "Delphi DCM3.x"),
]
NAME_RX = [(re.compile(t, re.I), f) for t, f in TOKENS]
# inside a dump the family is written in capitals, as the ECU's ident (EDC17C46, MED17.5.2, SID803A)
DUMP_RX = re.compile(rb"(?<![A-Za-z0-9])(" + rb"|".join(t.encode() for t, _ in TOKENS) + rb")[A-Z0-9.]{0,6}")
PREFIXES = (b"EDC", b"MED", b"MEV", b"ME7", b"ME 7", b"SID", b"PPD", b"PCR", b"SIMOS", b"MJD", b"IAW", b"DCM")
SPLIT = 24   # a folder row holds at most this many files before it is shown folder by folder


def slug(s):
    s = unicodedata.normalize("NFD", s.lower())
    s = "".join(c for c in s if not unicodedata.combining(c))
    return re.sub(r"[^a-z0-9]+", "-", s).strip("-")


def kind(path, full):
    n = path.lower()
    base = n.rsplit("/", 1)[-1]
    if n.endswith(IMAGES):
        return "i"
    if n.endswith(NOTES):
        return "n"
    if n.endswith(OTHER) or base in ("thumbs.db", "desktop.ini", ".ds_store"):
        return "o"
    with open(full, "rb") as f:
        if f.read(8).startswith(PACKED_MAGIC):
            return "p"
    return "d"


def families_in_names(text):
    return {f for rx, f in NAME_RX if rx.search(text)}


def family_in_dump(full, cache, sha):
    if sha not in cache:
        hits = collections.Counter()
        with open(full, "rb") as f:
            b = f.read()
        # bytes.find runs at memory speed; the pattern is only tried where a family's first letters are
        starts = set()
        for p in PREFIXES:
            i = b.find(p)
            while i != -1:
                starts.add(i)
                i = b.find(p, i + 1)
        end = -1
        for i in sorted(starts):
            if i < end:
                continue
            m = DUMP_RX.match(b, i)
            if not m:
                continue
            end = m.end()
            tok = m.group(1).decode("ascii", "replace").upper()
            for rx, fam in NAME_RX:
                if rx.match(tok):
                    hits[fam] += 1
                    break
        top = hits.most_common(2)
        cache[sha] = top[0][0] if top and (len(top) == 1 or top[0][1] > top[1][1]) else None
    return cache[sha]


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    lib = os.path.join(os.path.abspath(sys.argv[1]), "ecu-files")
    cat = {f["family"] for f in json.load(open(CATALOG, encoding="utf-8"))["families"]}
    assert {f for _, f in TOKENS} <= cat, {f for _, f in TOKENS} - cat
    with open(os.path.join(lib, "MANIFEST.tsv"), encoding="utf-8", newline="") as m:
        rows = list(csv.reader(m, delimiter="\t", quoting=csv.QUOTE_NONE))[1:]
    items = collections.OrderedDict()
    for path, size, sha, origin in sorted(rows, key=lambda r: r[0].lower()):
        o = origin.split(" > ")
        coll = "youyoukiller" if o[0].startswith("youyoukiller") else "DUMPS"
        parts = path.split("/")
        entry = o[1][:-4] if coll == "DUMPS" and o[1].endswith(".rar") else o[1]
        depth = 2 if coll == "youyoukiller" else 3 if "KWP2000" in entry else DEPTH.get(entry, 2)
        head = parts[:depth] if len(parts) > depth else parts
        key = "/".join(head)
        it = items.get(key)
        if it is None:
            it = items[key] = {"make": parts[0], "name": head[-1], "set": " › ".join(head[1:-1]), "path": key,
                               "from": coll, "dir": len(parts) > len(head), "files": [], "fam": {}}
        rel = "/".join(parts[len(head):])
        full = os.path.join(lib, path)
        it["files"].append([rel, int(size), kind(path, full), sha])
    # A folder of many files is usually a model's folder of engines ("A4/Turbo Diesel 1.9 TDI 110cv/…"): it is shown
    # as a row for each folder inside it (its own loose files stay in its row), down to rows of at most SPLIT files.
    def split(it):
        if not it["dir"] or len(it["files"]) <= SPLIT:
            return [it]
        subs = collections.OrderedDict()
        loose = []
        for f in it["files"]:
            first, sep, rest = f[0].partition("/")
            (subs.setdefault(first, []).append([rest] + f[1:]) if sep else loose.append(f))
        inner = " › ".join(x for x in (it["set"], it["name"]) if x)
        if len(subs) == 1 and not loose:      # a folder holding one folder: look through it
            (name, files), = subs.items()
            return split({**it, "fam": {}, "path": f"{it['path']}/{name}", "set": inner, "name": name, "files": files})
        if len(loose) <= SPLIT:
            out = [{**it, "fam": {}, "files": loose}] if loose else []
        else:                                 # many loose files: a row each
            out = [{**it, "fam": {}, "path": f"{it['path']}/{f[0]}", "set": inner, "name": f[0], "dir": False, "files": [[""] + f[1:]]}
                   for f in loose]
        for name, files in subs.items():
            out += split({**it, "fam": {}, "path": f"{it['path']}/{name}", "set": inner, "name": name, "dir": True, "files": files})
        return out

    flat = collections.OrderedDict()
    for it in items.values():
        for x in split(it):
            assert x["path"] not in flat, x["path"]
            flat[x["path"]] = x
    items = flat
    cache, stats = {}, collections.Counter()
    for it in items.values():
        for f in it["files"]:
            rel, size, k, sha = f
            if k != "d":
                continue
            named = families_in_names(f"{it['set']} {it['name']} {rel}")
            fam, how = (next(iter(named)), "n") if len(named) == 1 else (None, None)
            if not named:
                fam = family_in_dump(os.path.join(lib, it["path"], rel) if rel else os.path.join(lib, it["path"]), cache, sha)
                how = "d" if fam else None
            if fam and it["fam"].get(fam) != "n":
                it["fam"][fam] = how
            stats[how or "-"] += 1
        for f in it["files"]:
            del f[3]
    makes = collections.OrderedDict()
    for it in items.values():
        makes.setdefault(it["make"], []).append(it)
    last = ("Various makes", "Documents")
    order = sorted(makes, key=lambda m: (m in last, last.index(m) if m in last else 0, m.lower()))
    head = {
        "note": "Written by scripts/ecu_library.py from KAT-Dumps' ecu-files/MANIFEST.tsv. One row per car or ECU as the "
                "collections had it; files: [path in the row, bytes, kind d/i/n/o/p]; fam: ECU family -> n (named in "
                "the file names) or d (named in the dump's own text).",
        "repo": "https://github.com/KaraZajac/KAT-Dumps", "branch": "main", "folder": "ecu-files",
        "sources": {
            "youyoukiller": {"name": "youyoukiller.free.fr", "url": "http://youyoukiller.free.fr/ECU/", "date": "2026-11-25"},
            "DUMPS": {"name": "DUMPS", "note": "a 38-part RAR archive of ECU files sorted by make", "date": "2026-12-01"},
        },
    }
    out = json.dumps(head, ensure_ascii=False, indent=1)[:-2] + ',\n "makes": [\n'
    blocks = []
    for m in order:
        lines = [json.dumps({k: v for k, v in it.items() if k != "make" and (v or k in ("name", "path", "files"))},
                            ensure_ascii=False, separators=(",", ":")) for it in makes[m]]
        blocks.append(f'  {{"make": {json.dumps(m, ensure_ascii=False)}, "slug": "{slug(m)}", "items": [\n   '
                      + ",\n   ".join(lines) + "\n  ]}")
    out += ",\n".join(blocks) + "\n ]\n}\n"
    json.loads(out)
    with open(OUT, "w", encoding="utf-8") as f:
        f.write(out)
    nfiles = sum(len(it["files"]) for it in items.values())
    print(f"{len(items)} cars and ECUs of {len(makes)} makes, {nfiles} files -> {os.path.relpath(OUT, ROOT)} "
          f"({len(out.encode()) / 1e6:.1f} MB)")
    print(f"reads and maps with a family: from names {stats['n']}, from the dump's text {stats['d']}, none {stats['-']}")
    print(f"rows with a family: {sum(1 for it in items.values() if it['fam'])}; with two or more: "
          f"{sum(1 for it in items.values() if len(it['fam']) > 1)}")


if __name__ == "__main__":
    main()
