// build.mjs: builds kat.karazajac.io from this folder.
//
// index.html is written by hand. Every Markdown file here becomes a page at
// the address Jekyll gave it (radio.md becomes radio.html), so links into the
// docs keep working; heading anchors follow the rule GitHub Pages used
// (kramdown's GFM ids). Around the Markdown, this script builds what makes the
// site a reference work rather than a folder of notes:
//
//   - a box of facts beside every protocol's page, the recordings KAT reads
//     with it, the FCC IDs tied to it and the pages next to it;
//   - the tables: protocols.html, makes.html and a page per make,
//     captures.html, fcc.html, coverage.html, guides.html, changelog.html;
//   - the hardware: remotes.html and a page per remote (pictures of the
//     remote and its board, what its FCC filing says, the chips on it),
//     chips.html and a page per chip;
//   - example frames on every protocol's page, with the digits that hold
//     the serial, the button and the counter marked;
//   - search.json, which site.js searches.
//
// The facts come from data/: protocols.json is written by the decoders themselves
// (kat-core's src/protocols/site_data.rs), captures.json from the recordings and the
// pinned decode lists (scripts/site_data.py), fcc.json and coverage.json from
// the FCC filings that were read, taxonomy.json by hand; remotes_fcc.json (the
// filings' pictures and notes), remotes.json and chips.json (by hand: remotes
// whose owners sent pictures, and the chips), frames.json (example frames,
// scripts/site_frames.py), frames_hand.json (field maps by hand) and
// variants.json (by hand: names a decoder shows for a kind of remote that has
// a page of its own, such as Ford V1 (JLR)). Nothing
// outside this folder is needed but ../CHANGELOG.md, and the site builds
// without it.
//
// The web server runs this on every deploy (npm ci, then npm run build), so it
// stays small: one pinned dependency and no network access.
//
//   node build.mjs                      writes the site to dist/
//   node build.mjs --redirect <origin>  writes, for GitHub Pages, a page at
//                                       every old address that forwards the
//                                       reader to the same page on <origin>
import { readFileSync, writeFileSync, readdirSync, mkdirSync, rmSync, cpSync, existsSync } from 'node:fs';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHash } from 'node:crypto';
import { execFileSync } from 'node:child_process';
import { Marked } from 'marked';

const HERE = dirname(fileURLToPath(import.meta.url));
const OUT = join(HERE, 'dist');
const ORIGIN = 'https://kat.karazajac.io';
const REPO = 'https://github.com/KaraZajac/KAT';
/** The library with KAT's decoders. */
const CORE_REPO = 'https://github.com/KaraZajac/kat-core';
// The recordings and the firmware are kept in repositories of their own: KAT-Recordings (which KAT includes as its
// IMPORTS submodule; data/captures.json names it) and KAT-Dumps. Their files are linked there, never copied into the site.
const DUMPS_REPO = 'https://github.com/KaraZajac/KAT-Dumps';

// What in this folder is not part of the published site.
const SKIP = new Set(['build.mjs', 'package.json', 'package-lock.json', 'node_modules', 'dist',
  '_config.yml', 'og-card.html', 'README.md']);
// Pages that explain how to use KAT, in the order the guide list shows them.
const GUIDES = ['install', 'recording', 'radio', 'flipper_radio', 'transmit', 'session', 'analyze', 'timing_analysis', 'compare',
  'add_manually', 'flipper_key_files', 'hitag2_hell', 'unidentified_captures'];
// Pages about the reference work itself.
const REFERENCE = ['glossary', 'about', 'reports', 'team'];
// Research reports (PDFs under ../reports/): `page` is the doc page the report is attached to;
// `protocolPage` is the page of its row in the protocol table (Ford V1 (JLR) is an alias of Ford V1).
const REPORTS = [
  { slug: 'jlr', dir: '2026-jlr-rke-bj32-15k601', title: 'Ford V1 (JLR): a 32-bit key', page: 'ford_v1_jlr', protocolPage: 'ford_v1' },
  { slug: 'psa-older-code', dir: '2026-psa-rke-73373067', title: 'PSA legacy two-button remotes: a global key', page: 'psa', protocolPage: 'psa' },
  { slug: 'subaru-v1', dir: '2026-subaru-rke-cwtwb1u811', title: 'Subaru V1: a plaintext rolling code', page: 'subaru_v1', protocolPage: 'subaru_v1' },
  { slug: 'psa-2button-valeo', dir: '2026-psa-2button-valeo', title: 'PSA 2-Button: a cipher recovered from captures', page: 'psa_two_button', protocolPage: 'psa_two_button' },
  { slug: 'jlr-defender', dir: '2026-jlr-defender-rke-l663', title: 'Land Rover Defender (2023): an unauthenticated rolling code', page: 'jlr_v2', protocolPage: 'jlr_v2' },
  { slug: 'fca-hardened-hitag2', dir: '2026-fca-hardened-hitag2-rke', title: 'Hardened HiTag2 RKE (FCA): a per-session key', page: 'fiat_v2', protocolPage: 'fiat_v2' },
];
// protocol-table page -> its report, for the "report" link in the table and on the protocol row.
const reportByProtocolPage = new Map(REPORTS.map((r) => [r.protocolPage, r]));
// Pages that belong to the Firmware catalog (reading the fobs' firmware).
const FW_PAGES = ['mrk2'];
// The ECU / immobiliser section (the wired side): ecu.md is its index, the ecu_*.md its family pages.
const ECU_INDEX = 'ecu';
const ECU = [ECU_INDEX, 'ecu_catalog', 'ecu_psa', 'ecu_iaw_tms374', 'ecu_mercedes_temic', 'ecu_bmw'];

const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
const plural = (n, one, many = `${one}s`) => `${n.toLocaleString('en-US')} ${n === 1 ? one : many}`;

// ---------------------------------------------------------------------------
// Data

const data = (f) => JSON.parse(readFileSync(join(HERE, 'data', f), 'utf8'));
const PROTO = data('protocols.json');
const CAPS = data('captures.json');
const FCC = data('fcc.json');
const COV = data('coverage.json');
const TAX = data('taxonomy.json');
const ECUS = data('ecus.json');
const ECU_FILES = data('ecu_files.json');
const ECU_CATALOG = data('ecu_catalog.json');
const RFCC = data('remotes_fcc.json');
const ROWN = data('remotes.json');
/** Parts installed in the car, not carried. Parts catalogues list them for the same cars as the keys, so they are in
 *  the FCC data, but they are no remotes: the Smart Unit, SSU and LF control unit of the smart keyless systems
 *  Mitsubishi Electric filed for Mazda (by the product name in the filing), and two told by their internal photos. */
const CAR_UNITS = new Map([
  ['CQOEG06330', 'a boxed module with a receiver board and an internal antenna, not a key'],
  ['MLBHLIK6-1R', 'an immobilizer ring antenna with a connector, which mounts around the ignition lock'],
]);
const carUnit = (i) => CAR_UNITS.has(i?.id) || /\b(smart unit|lfu|ssu)\b/i.test(i?.product ?? '');
const CHIPS = data('chips.json');
const FRAMES = data('frames.json');
const FHAND = data('frames_hand.json');
const VARIANTS = data('variants.json');
// Firmware and memory images of key fobs and of the car modules that receive them: data/firmware.json, written by
// REFERENCES/tools/scripts/firmware-publish/build_catalog.py from sanitized dumps (the files are in KAT-Dumps' firmware/).
const FW = data('firmware.json');
// Key-programmer tool reference library (Autel MaxiIM, Keydiy), hosted as-is in KAT-Dumps' key-tool-data/.
const KT = data('key_tool_data.json');
const fwByProto = new Map();
for (const e of FW.entries) for (const p of e.protocols ?? []) (fwByProto.get(p) ?? fwByProto.set(p, []).get(p)).push(e);
const fwByRemote = new Map();
for (const e of FW.entries) for (const r of e.remotes ?? []) (fwByRemote.get(r) ?? fwByRemote.set(r, []).get(r)).push(e);
const fwSource = (e) => { const s = FW.sources[e.source]; return s?.url ? `<a href="${esc(s.url)}">${esc(s.name)}</a>` : esc(s?.name ?? e.source); };
const fwKind = (k) => (/VIN/.test(k) ? 'VIN' : /fob (table|record)/.test(k) ? 'fob records' : /constant/.test(k) ? 'manufacturer key'
  : /PIN/.test(k) ? 'PIN' : /immobili[sz]er/i.test(k) ? 'immobiliser code' : /key|master|ISN/i.test(k) ? 'keys' : k);
const fwBlanked = (e) => [...new Set(e.files.flatMap((f) => f.redactions.map((r) => fwKind(r.kind))))];
const fwFiles = (e) => e.files.map((f) => `<a href="${DUMPS_REPO}/raw/main/${repoPath(f.href)}" title="SHA-256 ${f.sha256}">${esc(f.region)}</a> <span class="dim">${size(f.size)}</span>`).join('<br>');
const fwLinks = (e) => [
  ...(e.protocols ?? []).filter((p) => rendered.has(p)).map((p) => `<a href="${p}.html">${esc(titles.get(p) ?? p)}</a>`),
  ...(e.remotes ?? []).map((s) => remotes.find((r) => r.slug === `remote-${s}`)).filter(Boolean).map((r) => `<a href="${r.slug}.html">${esc(r.short)}</a>`),
].join(', ');
function fwTable(entries, { ids = false, source = false } = {}) {
  const rows = entries.map((e) => {
    const b = fwBlanked(e), links = fwLinks(e);
    const name = ids ? `<strong>${esc(e.title)}</strong>` : `<a href="firmware.html#${esc(e.slug)}"><strong>${esc(e.title)}</strong></a>`;
    const radio = [e.frequency, e.keyless ? 'keyless' : ''].filter(Boolean).join(', ');
    return `<tr${ids ? ` id="${esc(e.slug)}"` : ''} data-q="${esc(`${e.title} ${e.make} ${e.module} ${e.chip}`.toLowerCase())}">
<td>${name}${e.series ? ` <span class="dim">${esc(e.series)}</span>` : ''}<br><span class="dim">${esc(e.module)}${e.archive ? ` · ${esc(e.archive)}` : ''}</span>${links ? `<br>${links}` : ''}</td>
<td>${esc(e.chip)}</td><td>${esc(radio || '–')}</td><td>${fwFiles(e)}</td>${source ? `<td>${fwSource(e)}</td>` : ''}
<td>${b.length ? esc(b.join(', ')) : e.source === 'transpondery' ? '<span class="dim">nothing: virgin template</span>' : '–'}</td></tr>`;
  }).join('\n');
  return `<div class="table-wrap"><table class="data sortable">
<thead><tr><th>Part or module</th><th>Chip</th><th>Radio</th><th>Files</th>${source ? '<th>Source</th>' : ''}<th>Blanked</th></tr></thead>
<tbody>
${rows}
</tbody></table></div>`;
}

const CODING = { Pwm: 'PWM', Manchester: 'Manchester', DifferentialManchester: 'Differential Manchester', Nrz: 'NRZ', Miller: 'Miller' };
const RF = { AM: 'AM (on-off keying)', FM: 'FM (2-FSK)', Both: 'AM and FM' };
const RF_SHORT = { AM: 'AM', FM: 'FM', Both: 'AM, FM' };
const KIND = { Vehicle: 'Car key fob or alarm remote', Gate: 'Gate, garage or home remote' };

/** An address for a file in the repository, each part of the path escaped. */
const repoPath = (path) => path.split('/').map(encodeURIComponent).join('/');
const blob = (path) => `${REPO}/blob/main/${repoPath(path)}`;
/** What moved from KAT to kat-core, and from src/radio/ and vendor/ to its folder radio/. */
const MOVED = /^(testdata\/|src\/((protocols|analysis|export|keystore|gpu)\/|(capture|b64|vuln_db)\.rs|radio\/(dsp|demodulator|pipeline|preset|tx|modulator|flipper_console)\.rs))/;
const RADIOS = /^(src\/radio|vendor)\//;
const moved = (path) => (MOVED.test(path) ? core(path) : RADIOS.test(path) ? core(path.replace('src/radio/', 'radio/src/').replace(/^vendor\//, 'radio/vendor/')) : blob(path));
/** A file or folder of kat-core; the pages name it `kat-core/<path>`. */
const core = (path) => `${CORE_REPO}/${path.endsWith('/') ? 'tree' : 'blob'}/main/${repoPath(path.replace(/\/$/, ''))}`;
/** A recording's address in KAT-Recordings: `kind` blob, raw or tree; `path` inside that repository (no IMPORTS/). */
const rec = (kind, path) => `${CAPS.repo}/${kind}/${CAPS.branch}/${repoPath(path)}`.replace(/\/$/, '');
const anchor = (s) => s.toLowerCase().normalize('NFD').replace(/[̀-ͯ]/g, '').replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '');

// The entries of a page, and the page of a name.
const entries = PROTO.protocols.filter((p) => p.page);
// A name KAT shows for a kind of remote with a page of its own (data/variants.json) is an entry of its own: the base
// entry with the facts that differ. It is still the base's decoder, so the decoder count stays as it is.
const variantOf = new Map();
for (const v of VARIANTS.variants) {
  const base = entries.find((p) => p.name === v.base);
  if (!base) throw new Error(`variants.json: ${v.name}: no entry named ${v.base}`);
  if (!existsSync(join(HERE, `${v.page}.md`))) throw new Error(`variants.json: ${v.name}: no page ${v.page}.md`);
  const { base: _, ...facts } = v;
  const e = { ...base, aliases: [], ...facts, variant_of: base.name };
  base.aliases = base.aliases.filter((a) => a !== v.name);
  entries.splice(entries.indexOf(base) + 1, 0, e);
  variantOf.set(v.name, e);
}
const byPage = new Map();
for (const p of entries) (byPage.get(p.page) ?? byPage.set(p.page, []).get(p.page)).push(p);
const byName = new Map(entries.map((p) => [p.name, p]));
/** The entry a display name in a recording's decode belongs to ("KeeLoq (DoorHan)" is KeeLoq's). */
const resolve = (display) => variantOf.get(display) ?? byName.get(PROTO.display_names[display] ?? display) ?? byName.get(display);
// A variant's example frames are those KAT showed under its name, taken out of its base's.
for (const [name, e] of variantOf) {
  const f = FRAMES.protocols[e.variant_of];
  const mine = f?.examples.filter((x) => x.name === name) ?? [];
  if (!mine.length) continue;
  const reads = CAPS.captures.flatMap((c) => c.reads.filter((r) => r.protocol === name).map((r) => [c.path, r.frames]));
  const frames = reads.reduce((n, [, k]) => n + k, 0), files = new Set(reads.map(([p]) => p)).size;
  FRAMES.protocols[name] = { bits: f.bits, examples: mine, fields: {}, files, frames };
  f.examples = f.examples.filter((x) => x.name !== name);
  f.frames -= frames;
  f.files -= files;
}

// Recordings.
for (const c of CAPS.captures) {
  c.id = `rec-${anchor(c.path)}`;
  c.name = c.path.split('/').pop();
  c.repo = `${CAPS.folder}/${c.path}`;
  // The car the file name gives (scripts/site_data.py): "2019 Chrysler Pacifica", or as much as it says.
  c.car = [c.year, c.make, c.model].filter(Boolean).join(' ');
  c.pages = new Set();
  for (const r of c.reads) {
    r.entry = resolve(r.protocol);
    if (r.entry) c.pages.add(r.entry.page);
  }
}
const capsOfPage = new Map();
for (const c of CAPS.captures) for (const p of c.pages) (capsOfPage.get(p) ?? capsOfPage.set(p, []).get(p)).push(c);
const capByRepoPath = new Map(CAPS.captures.map((c) => [c.repo, c]));

// Makes.
const tokens = (make) => make.split('/').map((t) => t.trim()).filter(Boolean);
for (const g of TAX.groups) {
  g.entries = entries.filter((p) => tokens(p.make).some((t) => g.tokens.includes(t)));
  g.pages = [...new Set(g.entries.map((p) => p.page))];
  g.captures = CAPS.captures.filter((c) => g.folders.includes(c.folder));
  g.fcc = FCC.ids.filter((i) => i.makes.some((m) => g.catalogue.includes(m)));
  g.href = `make-${g.slug}.html`;
}
// The firmware images and the ECU tuning files of a make group, by their make labels ("Hyundai / Kia", "Citroen",
// "Volkswagen Group"): a label belongs to the groups that have one of its names as a token, accents and case aside.
const foldName = (s) => s.normalize('NFD').replace(/[̀-ͯ]/g, '').toLowerCase().trim();
const LABEL_GROUP = { GM: 'gm', 'Volkswagen Group': 'vag', 'PSA Group': 'psa' };
const groupsOfLabel = (label) => TAX.groups.filter((g) => g.slug === LABEL_GROUP[label]
  || label.split(' / ').some((t) => g.tokens.some((k) => foldName(k) === foldName(t))));
for (const g of TAX.groups) {
  g.firmware = FW.entries.filter((e) => groupsOfLabel(e.make).includes(g));
  g.ecuMakes = ECU_FILES.makes.filter((m) => groupsOfLabel(m.make).includes(g));
}
const groupsOfPage = (page) => TAX.groups.filter((g) => g.pages.includes(page));
const groupOfFolder = (folder) => TAX.groups.find((g) => g.folders.includes(folder)) ?? TAX.captures_only.find((g) => g.folders.includes(folder));

// FCC IDs.
const famByKey = new Map(FCC.families.map((f) => [f.key, f]));
const fccOfPage = (page) => {
  // A variant's remotes are those filed under its own name, not its base decoder's.
  const names = new Set((byPage.get(page) ?? []).flatMap((p) => (p.variant_of ? [p.name] : [p.name, p.decoder])));
  return FCC.ids.filter((i) => i.protocols.some((n) => names.has(n)));
};
const EVIDENCE = {
  recording: ['recording', 'KAT reads a recording of this remote'],
  reference: ['reference', "The protocol's source names this FCC ID"],
  signal: ['signal match', "The filing's figures match the protocol; no recording confirms it"],
  assumed: ['assumed', 'Same maker, band and years as a filing that was read'],
};
const evidence = (e) => {
  const key = Object.keys(EVIDENCE).find((k) => e.startsWith(k)) ?? 'assumed';
  const [label, tip] = EVIDENCE[key];
  const auto = /only remote listed/.test(e);
  return `<span class="tag tag-${key === 'recording' && !auto ? 'ok' : key === 'reference' ? 'ok' : 'dim'}" title="${esc(auto ? 'KAT reads a recording of a car for which parts catalogues list this remote alone' : tip)}">${auto ? 'catalogue match' : label}</span>`;
};
const STATUS = {
  read: ['read', 'ok'], likely: ['likely read', 'warn'], known: ['signal known', 'warn'], blind: ['recorded, no data', 'bad'],
  unread: ['recorded, not read', 'bad'], filed: ['filing read', 'dim'], maybe: ['maybe', 'dim'],
};
/** A status tag. `row`: the FCC ID it stands beside. "Filing read" is a family's status; beside an ID whose
 *  own filing was not read it says so. */
const status = (s, row) => (s === 'filed' && row && !row.filing_read
  ? '<span class="tag tag-dim" title="The filing of another remote of this family was read; this one’s was not">family’s filing read</span>'
  : `<span class="tag tag-${STATUS[s]?.[1] ?? 'dim'}">${STATUS[s]?.[0] ?? esc(s)}</span>`);
/** Names joined by slashes ("Chevrolet/Buick/GMC/Holden") may break after one. Chromium takes such a string for
 *  one word, and one long make label set the width of its whole column. */
const slashes = (s) => esc(s).replace(/\//g, '/<wbr>');
// File paths in a fact box break after a slash ("src/protocols/" + "princeton.rs"), not inside a
// name as overflow-wrap alone broke them ("princeto" + "n.rs"). Only the text of <code> changes,
// never a link's address.
const codeBreaks = (html) => html.replace(/<code>([^<]*)<\/code>/g, (_, t) => `<code>${t.replace(/\//g, '/<wbr>')}</code>`);
/** A cell's text, or a dash where there is none. */
const orDash = (s) => (s ? esc(s) : '<span class="dim">–</span>');
/** The cell of an FCC ID: a link to its filing. The ID never breaks across lines. */
const fccCell = (id) => (RFCC_IDS.has(id)
  ? `<td class="fccid"><a href="remote-${anchor(id)}.html" title="The remote's page">${esc(id)}</a></td>`
  : `<td class="fccid"><a href="https://fccid.io/${encodeURIComponent(id)}" rel="noopener" title="The filing at fccid.io">${esc(id)}</a></td>`);
const RFCC_IDS = new Set(FCC.ids.map((i) => i.id));

// The numbers the pages quote. A decoder counts once, whatever names it shows; an entry that only
// replays saved frames (MARELLI) is no decoder.
const decoders = (category) => new Set(entries.filter((p) => p.registered && p.category === category && !/no decoder/i.test(p.encryption)).map((p) => p.decoder)).size;
const counts = {
  car: decoders('Vehicle'), gate: decoders('Gate'), decoders: decoders('Vehicle') + decoders('Gate'),
  recordings: CAPS.captures.length, read: CAPS.captures.filter((c) => c.reads.length).length,
  fcc: FCC.ids.length, makes: TAX.groups.length,
  // The groups that are car makers: the others (aftermarket alarms, encoder chips) have no parts catalogue.
  carmakers: TAX.groups.filter((g) => g.catalogue.length).length,
  remotes: FCC.ids.filter((i) => !carUnit(i)).length + ROWN.remotes.length,
  pictured: FCC.ids.filter((i) => !carUnit(i) && RFCC.remotes[i.id]?.photos.length).length + ROWN.remotes.filter((o) => o.photos.length).length,
  firmware: FW.entries.length,
};

// ---------------------------------------------------------------------------
// Small pieces of HTML

const mhz = (hz) => (hz / 1e6).toFixed(3).replace(/\.?0+$/, '');
const size = (b) => (b < 1024 ? `${b} B` : b < 1048576 ? `${Math.round(b / 1024)} kB` : b < 1073741824 ? `${(b / 1048576).toFixed(1)} MB` : `${(b / 1073741824).toFixed(2)} GB`);
const pageLink = (p, text) => `<a href="${p.page}.html">${esc(text ?? p.name)}</a>`;

function presetCell(c) {
  if (!c.preset) return '<span class="dim">–</span>';
  if (c.preset !== 'Custom' || !c.custom) return `<code>${esc(c.preset)}</code>`;
  const k = c.custom;
  const parts = [k.keying, k.deviation_hz ? `±${(k.deviation_hz / 1000).toFixed(1)} kHz` : null, k.baud ? `${(k.baud / 1000).toFixed(2)} kBd` : null].filter(Boolean);
  return `<code title="${esc(parts.join(', '))}">Custom</code> <span class="dim">${esc(parts.slice(0, 2).join(' '))}</span>`;
}

function readsCell(c, own) {
  if (!c.reads.length) return c.note ? `<span class="dim" title="${esc(c.note)}">not loaded</span>` : '<span class="dim">nothing read</span>';
  return c.reads.filter((r) => !own || own.has(r.entry?.page)).map((r) => {
    const name = r.entry ? `<a href="${r.entry.page}.html">${esc(r.protocol)}</a>` : esc(r.protocol);
    const n = r.distinct != null && r.distinct !== r.frames ? `${r.frames} frames, ${r.distinct} different` : plural(r.frames, 'frame');
    return `${name} <span class="dim">${n}</span>`;
  }).join('<br>');
}

/** Recordings in the order of the cars their names give: make, model, year; the unnamed last. */
const byCar = (a, b) => (!a.make - !b.make) || (a.make ?? '').localeCompare(b.make ?? '')
  || (!a.model - !b.model) || (a.model ?? '').localeCompare(b.model ?? '', 'en', { numeric: true })
  || (!a.year - !b.year) || (a.year ?? '').localeCompare(b.year ?? '') || a.path.localeCompare(b.path);
const carSortKey = (c) => `${c.make ? 0 : 1} ${c.make ?? ''} ${c.model ? 0 : 1} ${c.model ?? ''} ${c.year ? 0 : 1} ${c.year ?? ''} ${c.name}`.toLowerCase();
// A file name that may break after an underscore rather than inside a word.
const fileName = (name) => esc(name).replace(/_/g, '_<wbr>');
const msps = (sps) => (sps >= 1e6 ? `${+(sps / 1e6).toFixed(3)} MS/s` : `${+(sps / 1e3).toFixed(1)} kS/s`);
// What a row of recordings is, as the filter's buttons ask for it (site.js).
const recordingWords = (c) => `${c.path} ${c.car} ${c.reads.map((r) => r.protocol).join(' ')} ${c.reads.length ? 'is_read' : 'unread is_unread'} ${c.type} is_${c.type}`.toLowerCase();

/** A table of recordings. `own`: only the decodes of these pages are named. */
function captureTable(list, { own = null, folder = false, ids = false } = {}) {
  const rows = list.map((c) => `<tr${ids ? ` id="${c.id}"` : ''} data-q="${esc(recordingWords(c))}">
<td class="file"><a href="${rec('blob', c.path)}" title="${esc(c.repo)}">${fileName(c.name)}</a><a class="dl" href="${rec('raw', c.path)}" title="Download ${esc(c.name)}" aria-label="Download ${esc(c.name)}">↓</a></td>
<td class="car" data-s="${esc(carSortKey(c))}">${c.car ? esc(c.car) : '<span class="dim">–</span>'}</td>
${folder ? `<td>${esc(c.path.split('/').slice(0, -1).join('/'))}</td>` : ''}<td class="num" data-v="${c.frequency ?? 0}">${c.frequency ? mhz(c.frequency) : '–'}</td>
<td>${c.type === 'iq' ? `<code>${esc(c.format)}</code>${c.sample_rate ? ` <span class="dim">${msps(c.sample_rate)}</span>` : ''}` : presetCell(c)}</td>
<td>${c.type === 'raw' ? 'RAW' : c.type === 'iq' ? '<span title="The samples of the radio, zipped">IQ</span>' : c.type === 'key' ? `key file${c.key_protocol ? ` <span class="dim">${esc(c.key_protocol)}</span>` : ''}` : esc(c.type)}</td>
<td class="num" data-v="${c.seconds ?? 0}">${c.seconds ? `${c.seconds.toFixed(1)} s` : '–'}</td>
<td class="num" data-v="${c.bytes}"${c.raw_bytes ? ` title="${size(c.raw_bytes)} unzipped"` : ''}>${size(c.bytes)}</td>
<td>${readsCell(c, own)}</td></tr>`).join('\n');
  return `<div class="table-wrap"><table class="data sortable">
<thead><tr><th>File</th><th>Car</th>${folder ? '<th>Folder</th>' : ''}<th class="num">MHz</th><th>Preset</th><th>Type</th><th class="num">Length</th><th class="num">Size</th><th>KAT reads</th></tr></thead>
<tbody>
${rows}
</tbody></table></div>`;
}

function supportCell(p) {
  if (!p.registered) return '<span class="tag tag-dim" title="Ported and kept in the source, but not in the decoder list">not registered</span>';
  const tags = ['<span class="tag tag-ok">decode</span>'];
  if (p.encoder) tags.push('<span class="tag tag-ok">encode</span>');
  if (p.rtl433) tags.push('<span class="tag tag-dim" title="A port of rtl_433\'s decoder: receive only">rtl_433</span>');
  return tags.join(' ');
}

const timing = (p) => (p.te_short ? `${p.te_short} / ${p.te_long}` : '');

/** A table of protocol entries. */
function protocolTable(list, { make = true } = {}) {
  const rows = list.map((p) => {
    const caps = (capsOfPage.get(p.page) ?? []).filter((c) => c.reads.some((r) => r.entry === p)).length;
    const report = reportByProtocolPage.get(p.page);
    return `<tr data-q="${esc(`${p.name} ${p.aliases.join(' ')} ${p.make} ${CODING[p.coding] ?? p.coding} ${RF_SHORT[p.rf]} ${p.encryption} ${p.category === 'Vehicle' ? 'car vehicle' : 'gate garage'} ${p.encoder ? 'encode' : ''} ${p.rtl433 ? 'rtl_433' : ''} ${report ? 'report' : ''}`.toLowerCase())}">
<td>${pageLink(p)}${report ? ` <a class="report-tag" href="reports/${report.slug}.pdf" title="${esc(report.title)}">report</a>` : ''}</td>
${make ? `<td>${slashes(p.make)}</td>` : ''}<td>${p.category === 'Vehicle' ? 'Car' : 'Gate'}</td>
<td>${esc(CODING[p.coding] ?? p.coding)}</td>
<td class="nw">${RF_SHORT[p.rf] ?? esc(p.rf)}</td>
<td class="num" data-v="${p.te_short ?? 0}">${timing(p)}</td>
<td class="num" data-v="${p.bits ?? 0}">${p.bits ?? ''}</td>
<td>${esc(p.encryption)}</td>
<td class="nw">${supportCell(p)}</td>
<td class="num" data-v="${caps}">${caps ? `<a href="${p.page}.html#recordings">${caps}</a>` : ''}</td></tr>`;
  }).join('\n');
  return `<div class="table-wrap"><table class="data sortable">
<thead><tr><th>Protocol</th>${make ? '<th>Make</th>' : ''}<th>Kind</th><th>Line coding</th><th>RF</th><th class="num" title="Short and long pulse, µs">Pulses µs</th><th class="num" title="The shortest frame the decoder takes">Bits</th><th>Code</th><th>KAT</th><th class="num" title="Recordings in the library KAT reads with it">Rec.</th></tr></thead>
<tbody>
${rows}
</tbody></table></div>`;
}

function fccTable(list, { cars = true } = {}) {
  const rows = list.map((i) => {
    const fam = famByKey.get(i.family);
    const protos = i.protocols.map((n) => byName.get(n)).filter(Boolean);
    return `<tr id="fcc-${anchor(i.id)}" data-q="${esc(`${i.id} ${i.maker} ${i.makes.join(' ')} ${i.models} ${i.protocols.join(' ')} ${fam?.title ?? ''}`.toLowerCase())}">
${fccCell(i.id)}
<td>${orDash(titleCase(i.maker))}</td>
<td class="num" data-v="${i.granted.slice(0, 4) || 0}">${orDash(i.granted.slice(0, 4))}</td>
<td>${orDash(i.frequency)}</td>
${cars ? `<td title="${esc(i.models)}">${i.makes.length ? `${esc(i.makes.join(', '))}${i.years ? ` <span class="dim">${esc(i.years)}</span>` : ''}` : '<span class="dim">–</span>'}</td>` : ''}<td>${fam ? `<a href="fcc.html#fam-${fam.key}">${esc(fam.title)}</a>` : '<span class="dim">–</span>'}</td>
<td>${protos.length ? protos.map((p) => pageLink(p)).join(', ') : '<span class="dim">–</span>'}</td>
<td>${status(i.status, i)} ${i.status === 'read' || i.status === 'likely' ? evidence(i.evidence) : ''}</td></tr>`;
  }).join('\n');
  return `<div class="table-wrap"><table class="data sortable">
<thead><tr><th>FCC ID</th><th>Maker</th><th class="num">Year</th><th>Band</th>${cars ? '<th>Cars</th>' : ''}<th>Remote family</th><th>Protocol</th><th>Status</th></tr></thead>
<tbody>
${rows}
</tbody></table></div>`;
}

const titleCase = (s) => s.replace(/\b([A-Z])([A-Z]+)\b/g, (m, a, b) => (m.length <= 3 || /^(USA|LLC|GMBH)$/.test(m) ? m : a + b.toLowerCase()));

/** A filter box for the tables below it; `chips`: [label, word] buttons that each show only the rows with that word. */
const filterBox = (label, target, chips = []) => `<div class="table-find" data-filter="${target}">
<input type="search" placeholder="${esc(label)}" aria-label="${esc(label)}"><output aria-live="polite"></output>${chips.length ? `
<div class="chips" role="group" aria-label="Show only">${chips.map(([text, word]) => `<button type="button" data-word="${esc(word)}" aria-pressed="${word === ''}">${esc(text)}</button>`).join('')}</div>` : ''}
</div>`;

// ---------------------------------------------------------------------------
// Remotes, chips, example frames

/** A line of the data files, which is Markdown without blocks: code, emphasis, links to pages. */
const inlineMd = new Marked({
  gfm: true,
  renderer: {
    link({ href, tokens: toks }) {
      const to = pageHref(href);
      return `<a href="${esc(to)}"${/^https?:/.test(to ?? '') ? ' rel="noopener"' : ''}>${this.parser.parseInline(toks)}</a>`;
    },
    html({ text }) {
      return esc(text);
    },
  },
});
const inline = (s) => inlineMd.parseInline(String(s));

const chipByKey = new Map(CHIPS.chips.map((c) => [c.key, c]));
/** The recordings whose path in KAT-Recordings starts with one of `prefixes` (data/remotes.json). A prefix that finds
 *  nothing is an error: a file moved in the library would otherwise leave its remote's page quietly without it. */
const capsWith = (prefixes = [], who = '') => {
  for (const p of prefixes) if (!CAPS.captures.some((c) => c.path.startsWith(p))) throw new Error(`remotes.json: ${who}: no recording's path starts with ${p}`);
  return CAPS.captures.filter((c) => prefixes.some((p) => c.path.startsWith(p)));
};
const ownPhoto = (p) => ({ ...p, cap: inline(p.caption), by: p.source ? `<a href="${esc(p.source)}" rel="noopener">${esc(p.credit ?? 'Source')}</a>` : esc(p.credit ?? '') });
const filedPhoto = (id) => (p) => ({
  ...p, cap: `${esc(p.exhibit)}${p.date ? `, ${esc(p.date.slice(0, 4))}` : ''}`,
  by: `<a href="${esc(p.source)}" rel="noopener">FCC filing of ${esc(id)}</a>`,
});

/** Every remote the site has a page for: one per FCC ID, and the remotes whose owners sent pictures. */
const remotes = [];
for (const i of FCC.ids) {
  const r = RFCC.remotes[i.id] ?? { photos: [], notes: [], chips: [] };
  const x = ROWN.fcc_extra[i.id] ?? {};
  const named = r.chips.filter((k) => !(x.chips ?? []).some((c) => c.chip === k)).map((k) => ({ chip: k, note: 'named in the filing' }));
  remotes.push({
    slug: `remote-${anchor(i.id)}`, fcc: i, unit: carUnit(i), title: i.id, short: i.id, maker: titleCase(i.maker),
    groups: TAX.groups.filter((g) => i.makes.some((m) => g.catalogue.includes(m))),
    entries: [...new Set([...i.protocols, ...(x.protocols ?? [])])].map((n) => byName.get(n)).filter(Boolean),
    photos: [...(x.photos ?? []).map(ownPhoto), ...r.photos.map(filedPhoto(i.id))],
    notes: r.notes, chips: [...(x.chips ?? []), ...named], facts: [], cars: null,
    captures: capsWith(x.recordings, i.id), note: x.note ?? null, summary: null,
    // Recordings of cars the catalogues list this remote for (the coverage map's ties): maybe of another remote.
    carCaptures: CAPS.captures.filter((c) => (i.recordings ?? []).includes(c.path) && !(x.recordings ?? []).some((p) => c.path.startsWith(p))),
  });
}
for (const o of ROWN.remotes) {
  remotes.push({
    // fcc_id: a filing outside the US coverage map (no US car listed), shown and credited but not in fcc.json
    slug: `remote-${o.slug}`, fcc: null, fccId: o.fcc_id ?? null, unit: false, title: o.title, short: o.short, maker: o.maker,
    groups: TAX.groups.filter((g) => g.slug === o.group),
    entries: o.protocols.map((n) => byName.get(n)).filter(Boolean),
    photos: o.photos.map(ownPhoto), notes: [], chips: o.chips ?? [], facts: o.facts ?? [], cars: o.cars ?? null,
    captures: capsWith(o.recordings, o.slug), note: null, summary: o.summary ?? null,
  });
}
for (const r of remotes) for (const c of r.chips) if (!chipByKey.has(c.chip)) throw new Error(`${r.slug}: chip ${c.chip} is not in data/chips.json`);
// What remotes.json adds to a filing shows only on that filing's page: an FCC ID the site has no page for would lose it.
for (const id of Object.keys(ROWN.fcc_extra)) if (!RFCC_IDS.has(id)) throw new Error(`remotes.json: fcc_extra ${id} is not in data/fcc.json`);
// A firmware entry links the remote pages it belongs to; one that names no page would lose its link without a word.
for (const e of FW.entries) for (const s of e.remotes ?? []) if (!remotes.some((r) => r.slug === `remote-${s}`)) throw new Error(`firmware.json: ${e.slug}: there is no page remote-${s}`);
const remotesOfPage = (page) => remotes.filter((r) => r.entries.some((e) => e.page === page));
const remotesOfChip = (key) => remotes.filter((r) => r.chips.some((c) => c.chip === key));
/** Remotes with pictures first, then those KAT reads, then by ID. */
const byInterest = (a, b) => (b.photos.length > 0) - (a.photos.length > 0) || (b.fcc == null) - (a.fcc == null)
  || (b.entries.length > 0) - (a.entries.length > 0) || a.short.localeCompare(b.short);

const thumbSize = (p, max = 320) => { const k = Math.min(1, max / Math.max(p.w, p.h)); return `width="${Math.round(p.w * k)}" height="${Math.round(p.h * k)}"`; };
const figure = (p, alt) => `<figure class="shot"><a href="${esc(p.src)}"><img src="${esc(p.thumb)}" ${thumbSize(p)} loading="lazy" alt="${esc(alt)}"></a>
<figcaption>${p.cap}${p.by ? ` <span class="by">${p.by}</span>` : ''}</figcaption></figure>`;

function remoteCard(r) {
  const i = r.fcc;
  const sub = [r.maker, i?.frequency, i?.granted?.slice(0, 4)].filter(Boolean).join(' · ');
  const cars = i?.makes.length ? `${i.makes.join(', ')}${i.years ? ` ${i.years}` : ''}` : r.groups.map((g) => g.short).join(', ');
  const q = `${r.title} ${r.short} ${r.maker} ${i?.models ?? ''} ${cars} ${r.entries.map((e) => e.name).join(' ')} ${r.chips.map((c) => chipByKey.get(c.chip).name).join(' ')} ${r.photos.length ? 'picture' : ''}`.toLowerCase();
  const p = r.photos[0];
  return `<a class="fob-card" href="${r.slug}.html" data-q="${esc(q)}">
<span class="fob-img">${p ? `<img src="${esc(p.thumb)}" ${thumbSize(p)} loading="lazy" alt="">` : '<span class="fob-none">no picture</span>'}</span>
<span class="fob-name">${esc(r.short)}</span>
<span class="fob-sub">${esc(sub)}</span>
${cars ? `<span class="fob-cars">${esc(clip(cars, 70))}</span>` : ''}
${r.entries.length ? `<span class="fob-tags">${r.entries.slice(0, 2).map((e) => `<span class="tag tag-ok">${esc(e.name)}</span>`).join(' ')}</span>` : ''}
</a>`;
}
const remoteGrid = (list) => `<div class="fob-grid">\n${list.map(remoteCard).join('\n')}\n</div>`;

// --- example frames

const FIELD = { serial: 'Serial', button: 'Button', counter: 'Counter', check: 'Check', code: 'Code', fixed: 'Fixed' };
/** Protocols whose button names depend on the kind of frame: an example shows the code alone. */
const NAMES_BY_FRAME = new Set(['PSA']);
const GENERIC = { 1: 'Lock', 2: 'Unlock', 4: 'Trunk', 8: 'Panic' };
const buttonName = (entry, code) => (code == null || NAMES_BY_FRAME.has(entry.name) ? ''
  : entry.buttons?.find(([c]) => c === code)?.[1] ?? (entry.generic_buttons ? GENERIC[code] ?? '' : ''));

/** The example frames of one entry: a table of data words with the fields' digits marked, and where each field lies. */
function frameBlock(entry, many) {
  const f = FRAMES.protocols[entry.name];
  if (!f?.examples.length) return '';
  const hand = FHAND.protocols[entry.name];
  const fields = hand ? hand.fields : Object.entries(f.fields).map(([kind, x]) => ({ kind, name: FIELD[kind], ...x }));
  const showExtra = !hand?.hide_extra && f.examples.some((e) => e.extra != null);
  const digits = (word) => Math.max(1, ...f.examples.map((e) => (e[word] ?? '').length), ...fields.filter((x) => x.word === word).map((x) => Math.ceil((x.offset + x.width) / 4)));
  const hex = (value, word) => {
    if (value == null) return '<span class="dim">–</span>';
    const n = digits(word);
    return `<code class="frame-hex">${[...value.padStart(n, '0')].map((ch, k) => {
      const lo = 4 * (n - 1 - k);
      const hits = fields.filter((x) => x.word === word && x.offset < lo + 4 && x.offset + x.width > lo);
      const whole = hits.length === 1 && hits[0].offset <= lo && hits[0].offset + hits[0].width >= lo + 4;
      return `<span${hits.length ? ` class="${whole ? `f-${hits[0].kind}` : 'f-mixed'}" title="${esc(hits.map((x) => x.name).join(' / '))}"` : ''}>${ch}</span>`;
    }).join('')}</code>`;
  };
  const rows = f.examples.map((e) => {
    const cap = capByRepoPath.get(`${CAPS.folder}/${e.file}`);
    const name = buttonName(entry, e.button);
    return `<tr><td>${hex(e.data, 'data')}</td>${showExtra ? `<td>${hex(e.extra, 'extra')}</td>` : ''}
<td class="mono">${e.serial ?? '<span class="dim">–</span>'}</td>
<td>${e.button == null ? '<span class="dim">–</span>' : `<span class="mono">${e.button.toString(16).toUpperCase()}</span>${name ? ` ${esc(name)}` : ''}`}</td>
<td class="mono">${e.counter ?? '<span class="dim">–</span>'}</td>
<td class="file">${cap ? `<a href="${rec('blob', cap.path)}" title="${esc(cap.repo)}">${esc(cap.name)}</a>` : esc(e.file.split('/').pop())}${e.name !== entry.name ? ` <span class="dim">${esc(e.name)}</span>` : ''}</td></tr>`;
  }).join('\n');
  const where = (x) => {
    const hi = x.offset + x.width - 1;
    const bits = x.width === 1 ? `bit ${x.offset}` : `bits ${hi} to ${x.offset}`;
    const how = x.how === 'reversed' ? ', read backwards' : x.how === 'inverted' ? ', inverted' : '';
    const seen = x.frames ? ` <span class="dim">(${x.values === 1 ? 'one value' : `${x.values.toLocaleString('en-US')} different values`} in ${plural(x.frames, 'frame')})</span>` : '';
    return `<li><span class="f-key f-${x.kind}"></span><strong>${esc(x.name)}</strong>: ${bits} of the ${x.word === 'extra' ? 'extra' : 'data'} word${how}${x.note ? `; ${inline(x.note)}` : ''}${seen}</li>`;
  };
  const missing = hand ? [] : ['serial', 'button', 'counter'].filter((k) => !(k in f.fields) && f.examples.some((e) => e[k] != null));
  return `${many ? `<h3>${esc(entry.name)}</h3>\n` : ''}<div class="table-wrap"><table class="data frames">
<thead><tr><th title="The frame as KAT shows it: up to 64 bits, in hexadecimal">Data word</th>${showExtra ? '<th title="What is left of a frame longer than 64 bits">Extra</th>' : ''}<th>Serial</th><th>Button</th><th>Counter</th><th>Recording</th></tr></thead>
<tbody>
${rows}
</tbody></table></div>
${fields.length ? `<ul class="frame-fields">\n${fields.slice().sort((a, b) => (a.word === b.word ? b.offset - a.offset : a.word === 'data' ? -1 : 1)).map(where).join('\n')}\n</ul>` : ''}
${hand?.note ? `<p class="note">${inline(hand.note)}</p>` : ''}${missing.length ? `<p class="note">The ${missing.join(' and the ')} ${missing.length > 1 ? 'are' : 'is'} not marked: no run of bits of the data word gives ${missing.length > 1 ? 'them' : 'it'} in every frame, so KAT works ${missing.length > 1 ? 'them' : 'it'} out (by decrypting, or from bits that are spread over the frame).</p>` : ''}`;
}

function frameSection(page) {
  const list = (byPage.get(page) ?? []).filter((p) => FRAMES.protocols[p.name]?.examples.length);
  if (!list.length) return '';
  const n = list.reduce((m, p) => m + FRAMES.protocols[p.name].frames, 0);
  return `<h2 id="example-frames">Example frames<a class="h-anchor" href="#example-frames" aria-label="Link to this section">#</a></h2>
<p>Frames KAT reads from recordings in the <a href="captures.html">library</a>, as KAT shows them: the data word in hexadecimal (bit 0 is its last bit), and the serial, button and counter KAT gives for it. A digit is marked where its bits hold a field: a field is listed only when the same bits give KAT's value in every frame of the protocol in the library (${plural(n, 'frame')} here). The digits left unmarked are the rest of the frame: fixed bits, a checksum, an encrypted part; the sections above say which.</p>
${list.map((p) => frameBlock(p, list.length > 1)).join('\n')}`;
}

// --- a remote's page

function remotePage(r, parts) {
  const i = r.fcc;
  const toc = [];
  const h2 = (id, text) => { toc.push({ depth: 2, id, text }); return `<h2 id="${id}">${text}<a class="h-anchor" href="#${id}" aria-label="Link to this section">#</a></h2>`; };
  const row = (k, v) => (v ? `<div><dt>${k}</dt><dd>${v}</dd></div>` : '');
  const fam = i ? famByKey.get(i.family) : null;
  const hero = r.photos[0];
  const fwr = fwByRemote.get(r.slug.replace(/^remote-/, '')) ?? [];   // page slugs carry remote-, data/remotes.json slugs do not
  const box = `<aside class="infobox" aria-label="Facts about ${esc(r.short)}">
${hero ? `<a class="infobox-img" href="${esc(hero.src)}"><img src="${esc(hero.thumb)}" ${thumbSize(hero)} alt="${esc(r.short)}"></a>` : ''}
<div class="infobox-title">${esc(r.short)}</div>
<div class="infobox-sub">${i ? esc(titleCase(i.product) || 'Remote') : 'Remote'}</div>
<dl>
${row('FCC ID', i ? `<a href="https://fccid.io/${encodeURIComponent(i.id)}" rel="noopener" title="The filing at fccid.io"><code>${esc(i.id)}</code></a>`
    : r.fccId ? `<a href="https://fccid.io/${encodeURIComponent(r.fccId)}" rel="noopener" title="The filing at fccid.io"><code>${esc(r.fccId)}</code></a>`
    : '<span class="dim">none: not a US remote</span>')}
${row('Maker', esc(r.maker))}
${row('Granted', i?.granted ? esc(i.granted) : '')}
${row('Band', i?.frequency ? esc(i.frequency) : '')}
${row('Makes', r.groups.length ? r.groups.map((g) => `<a href="${g.href}">${esc(g.short)}</a>`).join(', ') : i?.makes.length ? esc(i.makes.join(', ')) : '')}
${row('Years', i?.years ? `${esc(i.years)} <span class="dim">catalogues</span>` : '')}
${row('Family', fam ? `<a href="fcc.html#fam-${fam.key}">${esc(fam.title)}</a>` : '')}
${row('Protocol', r.entries.length ? r.entries.map((e) => pageLink(e)).join(', ') : i ? '<span class="dim">none tied yet</span>' : '')}
${row('Status', i ? `${status(i.status, i)} ${i.status === 'read' || i.status === 'likely' ? evidence(i.evidence) : ''}` : '')}
${row('Chips', r.chips.map((c) => `<a href="chip-${c.chip}.html">${inline(chipByKey.get(c.chip).name)}</a>`).join(', '))}
${row('Recordings', [r.captures.length ? `<a href="#recordings">${plural(r.captures.length, 'file')}</a>` : '', r.carCaptures?.length ? `<a href="#car-recordings">${plural(r.carCaptures.length, 'of its cars', 'of its cars')}</a>` : ''].filter(Boolean).join(', '))}
${row('Firmware', fwr.length ? `<a href="#firmware">${plural(fwr.reduce((n, e) => n + e.files.length, 0), 'image')}</a>` : '')}
${r.facts.map(([k, v]) => row(esc(k), inline(v))).join('\n')}
</dl>
</aside>
`;
  const lead = i
    ? `<p class="lead"><code>${esc(i.id)}</code> is the FCC ID of ${r.unit ? `a part installed in the car, not a remote: its filing calls it “${esc(titleCase(i.product))}”` : i.product ? `a remote its filing calls “${esc(titleCase(i.product))}”` : 'a car remote'}${r.maker ? `, by ${esc(r.maker)}` : ''}${i.granted ? `, granted in ${esc(i.granted.slice(0, 4))}` : ''}.${CAR_UNITS.has(i.id) ? ` Its internal photos show ${esc(CAR_UNITS.get(i.id))}.` : ''}${i.models ? ` Parts catalogues list it for the ${esc(i.models)}${i.years ? ` (${esc(i.years)})` : ''}${r.unit ? ', with the keys of the system' : ''}.` : ''}</p>${r.note ? `\n<p>${inline(r.note)}</p>` : ''}`
    : `<p class="lead">${inline(r.summary ?? '')}</p>`;
  const pictures = r.photos.length ? `${h2('pictures', 'Pictures')}
<div class="shots">
${r.photos.map((p) => figure(p, `${r.short}: ${unentity(p.cap.replace(/<[^>]+>/g, ''))}`)).join('\n')}
</div>
${i && r.photos.some((p) => p.exhibit) ? `<p class="note">Pictures marked “FCC filing” are from the filing's exhibit of internal photos; a picture's source line opens the exhibit.</p>` : ''}` : '';
  const filing = r.notes.length ? `${h2('filing', 'What the filing says')}
<p>Notes taken from the exhibits of the <a href="https://fccid.io/${encodeURIComponent(i.id)}" rel="noopener">filing</a>. Text in quotation marks is the filing's own. A note marked <span class="tag tag-ok">quoted</span> has every one of its quotations found again in the text of the exhibits; the others were read from scanned pages and figures, where a search cannot check them.</p>
<dl class="filing">
${r.notes.map((n) => `<div><dt>${esc(n.label)}${n.quoted ? ' <span class="tag tag-ok" title="Every quotation in this note is in the text of the exhibits">quoted</span>' : ''}</dt>
<dd>${n.lines.length === 1 ? inline(n.lines[0]) : `${n.lines[0].endsWith(':') || n.lines.length > 1 ? `<ul>${n.lines.map((l) => `<li>${inline(l)}</li>`).join('')}</ul>` : inline(n.lines[0])}`}</dd></div>`).join('\n')}
</dl>` : '';
  const cars = i?.models ? `${h2('cars', 'Cars')}
<p>North American parts catalogues list this remote for: ${esc(i.models)}${i.years ? `, ${esc(i.years)}` : ''} (${plural(i.model_years, 'model-year')}). The lists come from shops' catalogues and carry their mistakes; years between the first and last a catalogue lists are filled in.</p>`
    : r.cars ? `${h2('cars', 'Cars')}\n<p>${inline(r.cars)}</p>` : '';
  const proto = r.entries.length ? `${h2('protocol', 'Protocol')}
<p>${i ? `KAT ties this remote to ${r.entries.map((e) => pageLink(e)).join(', ')}: ${status(i.status, i)} ${i.status === 'read' || i.status === 'likely' ? evidence(i.evidence) : ''}${fam ? ` It belongs to the family “<a href="fcc.html#fam-${fam.key}">${esc(fam.title)}</a>”: ${esc(fam.signal)}.` : ''}`
    : `KAT reads this remote as ${r.entries.map((e) => pageLink(e)).join(', ')}.`}</p>
<ul>
${r.entries.map((e) => `<li>${pageLink(e)} <span class="dim">${esc([CODING[e.coding] ?? e.coding, RF_SHORT[e.rf] ?? e.rf, e.te_short ? `${e.te_short} / ${e.te_long} µs` : null, e.bits ? `${e.bits} bits` : null, e.encryption].filter(Boolean).join(' · '))}</span> ${supportCell(e)}</li>`).join('\n')}
</ul>` : i && fam ? `${h2('protocol', 'Protocol')}
<p>No KAT protocol is tied to this remote yet. It belongs to the family “<a href="fcc.html#fam-${fam.key}">${esc(fam.title)}</a>”: ${esc(fam.signal)}. ${status(i.status, i)}</p>` : '';
  const chips = r.chips.length ? `${h2('chips', 'Chips')}
<ul>
${r.chips.map((c) => `<li><a href="chip-${c.chip}.html">${inline(chipByKey.get(c.chip).name)}</a> <span class="dim">${esc(chipByKey.get(c.chip).kind)}</span>: ${inline(c.note)}.</li>`).join('\n')}
</ul>` : '';
  const recs = r.captures.length ? `${h2('recordings', 'Recordings')}
<p>${plural(r.captures.length, 'recording')} of this remote in the <a href="captures.html">library</a>.</p>
${captureTable(r.captures.slice().sort((a, b) => a.path.localeCompare(b.path)), { folder: true })}` : '';
  const carRecs = r.carCaptures?.length ? `${h2('car-recordings', 'Recordings of its cars')}
<p>${plural(r.carCaptures.length, 'recording')} in the <a href="captures.html">library</a> of cars the parts catalogues list this remote for. A car often has more than one remote over its years and markets, so a recording here may be of another one; the status above says how sure the tie is.</p>
${captureTable(r.carCaptures.slice().sort(byCar), { folder: true })}` : '';
  const firmware = fwr.length ? `${h2('firmware', 'Firmware')}
<p>Memory images of this kind of key. ${fwr.every((e) => e.source === 'transpondery') ? "They are factory renewal templates of the same part family, not this key's own memory, so they hold no keys, IDs or counters." : 'Each was sanitized before publication.'} <a href="firmware.html">Firmware</a> lists every image KAT publishes.</p>
${fwTable(fwr)}` : '';
  const frames = r.entries.length && !i ? r.entries.map((e) => frameSection(e.page)).join('\n') : '';
  if (frames) toc.push({ depth: 2, id: 'example-frames', text: 'Example frames' });
  const g = r.groups[0];
  const near = remotes.filter((x) => x !== r && !x.unit && g && x.groups.includes(g)).sort(byInterest).slice(0, 30);
  return wikiPage({
    file: `${r.slug}.html`, title: r.title, wide: false,
    description: clip(i ? `${i.id}: ${titleCase(i.product) || 'car remote'} by ${r.maker}${i.models ? `, for the ${i.models}` : ''}. Pictures of the board, what the FCC filing says and the KAT protocol that reads it.` : unentity((r.summary ?? '').replace(/[`*\[\]]|\([^)]*\.md[^)]*\)/g, ''))),
    trail: [['./', 'KAT'], ['remotes.html', 'Remotes'], ...(g ? [[g.href, g.short]] : [])],
    side: tocList(toc) + sideList(g ? `${g.short} remotes` : '', near.map((x) => [`${x.slug}.html`, x.short]), `${r.slug}.html`),
    lead: box, body: `${lead}\n${pictures}\n${filing}\n${cars}\n${proto}\n${frames}\n${chips}\n${firmware}\n${recs}\n${carRecs}\n`,
    foot: `      <div class="doc-foot"><a href="remotes.html">← All remotes</a><span>${i ? `The filing: <a href="https://fccid.io/${encodeURIComponent(i.id)}" rel="noopener">fccid.io/${esc(i.id)}</a>, a mirror of the FCC's database.` : r.fccId && r.photos.length ? `The pictures are the internal photos of its FCC filing, <a href="https://fccid.io/${encodeURIComponent(r.fccId)}" rel="noopener">fccid.io/${esc(r.fccId)}</a>, a public record.`
    : r.photos.length ? 'The pictures were sent in by the remote’s owner.' : 'No pictures of this key yet.'}</span></div>`,
  }, parts);
}

function chipPage(c, parts) {
  const list = remotesOfChip(c.key).sort(byInterest);
  const pagesOf = (c.pages ?? []).filter((p) => byPage.has(p));
  const box = `<aside class="infobox" aria-label="Facts about ${esc(c.name)}">
<div class="infobox-title">${inline(c.name)}</div>
<div class="infobox-sub">${esc(c.kind)}</div>
<dl>
${c.maker ? `<div><dt>Maker</dt><dd>${esc(c.maker)}</dd></div>` : ''}
<div><dt>Data sheet</dt><dd>${c.datasheet ? `<a href="${esc(c.datasheet.url)}" rel="noopener">${esc(c.datasheet.title)}</a>` : '<span class="dim">none found in public</span>'}</dd></div>
<div><dt>Remotes</dt><dd>${list.length || '<span class="dim">none pictured</span>'}</dd></div>
${pagesOf.length ? `<div><dt>Protocols</dt><dd>${pagesOf.map((p) => `<a href="${p}.html">${esc(titles.get(p) ?? p)}</a>`).join(', ')}</dd></div>` : ''}
</dl>
</aside>
`;
  return wikiPage({
    file: `chip-${c.key}.html`, title: unentity(inline(c.name).replace(/<[^>]+>/g, '')),
    description: clip(`${c.name.replace(/`/g, '')}${c.maker ? ` (${c.maker})` : ''}: ${c.kind.toLowerCase()}. ${unentity(c.text.replace(/[`*\[\]]|\([^)]*\)/g, ''))}`),
    trail: [['./', 'KAT'], ['remotes.html', 'Remotes'], ['chips.html', 'Chips']],
    side: sideList('Chips', CHIPS.chips.map((x) => [`chip-${x.key}.html`, x.name.replace(/`/g, '')]), `chip-${c.key}.html`),
    lead: box,
    body: `<p class="lead">${inline(c.text)}</p>
${list.length ? `<h2 id="remotes">Remotes<a class="h-anchor" href="#remotes" aria-label="Link to this section">#</a></h2>
<ul>
${list.map((r) => `<li><a href="${r.slug}.html">${esc(r.short)}</a>${r.maker ? ` <span class="dim">${esc(r.maker)}</span>` : ''}: ${inline(r.chips.find((x) => x.chip === c.key).note)}.</li>`).join('\n')}
</ul>
${remoteGrid(list.filter((r) => r.photos.length))}` : ''}`,
    foot: '      <div class="doc-foot"><a href="chips.html">← All chips</a><span>A chip is listed where a picture of a board shows it or an FCC filing names it.</span></div>',
  }, parts);
}

// ---------------------------------------------------------------------------
// Markdown to HTML

/** Jekyll front matter (`---` … `---`) at the top of a file, removed. */
const stripFrontMatter = (src) => src.replace(/^---\r?\n[\s\S]*?\r?\n---\r?\n/, '');

/** The plain text of inline tokens: what a reader sees, without markup. */
function plain(toks = []) {
  return toks.map((t) => (t.tokens ? plain(t.tokens) : t.type === 'br' ? ' ' : t.text ?? '')).join('');
}
const unentity = (s) => s.replace(/&(amp|lt|gt|quot|#39);/g, (_, e) => ({ amp: '&', lt: '<', gt: '>', quot: '"', '#39': "'" })[e]);

// kramdown's GFM header ids: lowercase the heading's source text, drop all but
// letters, digits, underscores, hyphens and spaces, make each space a hyphen,
// and number repeats -1, -2 …
function slugger() {
  const seen = new Map();
  return (rawText) => {
    const base = rawText.toLowerCase().replace(/[^\p{L}\p{M}\p{N}\p{Pc}\- \t]/gu, '').replace(/[ \t]/g, '-');
    const n = seen.has(base) ? seen.get(base) + 1 : 0;
    seen.set(base, n);
    return n ? `${base}-${n}` : base;
  };
}

/** A link to a sibling page's .md, pointed at its .html. Other links stay. */
function pageHref(href) {
  const m = /^(?:docs\/)?([A-Za-z0-9_.-]+)\.md(#.*)?$/.exec(href ?? '');
  return m ? `${m[1]}.html${m[2] ?? ''}` : href;
}

/** Cut a description to about `max` characters, at a word. */
function clip(s, max = 200) {
  if (s.length <= max) return s;
  return s.slice(0, s.lastIndexOf(' ', max)).replace(/[\s,;:.(–—-]+$/, '') + '…';
}

/** Where a path named in the text can be opened: a recording, a folder of them, a source file. */
function pathHref(text) {
  const t = text.replace(/[.,;:]+$/, '');
  if (capByRepoPath.has(t)) return rec('blob', capByRepoPath.get(t).path);
  const dir = t.replace(/\/$/, '');
  if (dir === CAPS.folder) return CAPS.repo;
  if (/^IMPORTS\/[^*…{<]+$/.test(dir) && CAPS.captures.some((c) => c.repo.startsWith(`${dir}/`))) return rec('tree', dir.slice(CAPS.folder.length + 1));
  // The changelog names files as they were called before the decoders moved to kat-core.
  if (/^(src|scripts|testdata)\/[\w./-]+\.(rs|py|txt)$/.test(t)) return moved(t);
  if (/^kat-core\/(src|testdata|radio\/src|radio\/vendor)\/([\w./-]+\.(rs|cl|wgsl|txt)|[\w./-]*\/)$/.test(t)) return core(t.slice('kat-core/'.length));
  if (/^docs\/[\w-]+\.md$/.test(t)) return pageHref(t);
  return null;
}

/**
 * A Markdown page as parts: its title, the facts under the title ("Rust
 * module:", "Reference:"), its sections for the list beside it, and its body
 * without the title.
 */
function render(name, src) {
  const slug = slugger();
  let title = null, section = '', overview = null, first = null, figures = 0;
  const meta = [], toc = [];
  const marked = new Marked({
    gfm: true,
    renderer: {
      heading({ tokens: toks, depth, text }) {
        const id = slug(text);
        const words = unentity(plain(toks)).trim();
        section = words.toLowerCase();
        if (depth === 1 && title == null) {
          title = words;
          return '';
        }
        if (depth === 2 || depth === 3) toc.push({ depth, id, text: words });
        return `<h${depth} id="${esc(id)}">${this.parser.parseInline(toks)}<a class="h-anchor" href="#${esc(id)}" aria-label="Link to this section">#</a></h${depth}>\n`;
      },
      paragraph({ tokens: toks }) {
        // The label lines under the title go into the box of facts.
        const label = toks[0]?.type === 'strong' && plain(toks[0].tokens).trim().endsWith(':');
        if (label && !toc.length && title != null && section === title.toLowerCase()) {
          let cur = null;
          for (const t of toks) {
            if (t.type === 'strong' && plain(t.tokens).trim().endsWith(':')) {
              cur = { label: plain(t.tokens).trim().slice(0, -1), tokens: [] };
              meta.push(cur);
            } else if (cur && t.type !== 'br') cur.tokens.push(t);
          }
          for (const m of meta) if (m.tokens) { m.html = this.parser.parseInline(m.tokens).trim(); delete m.tokens; }
          return '';
        }
        // An image alone in its paragraph, with a title, is a numbered figure: the title is its caption
        // (inline Markdown), the image opens full size, and "#wide" on its address lets it use the margin.
        if (toks.length === 1 && toks[0].type === 'image' && toks[0].title) {
          const { href, title: caption, text: alt } = toks[0];
          const wide = href.endsWith('#wide');
          const src = wide ? href.slice(0, -'#wide'.length) : href;
          figures += 1;
          return `<figure class="fig${wide ? ' wide' : ''}"><a href="${esc(src)}"><img src="${esc(src)}" alt="${esc(unentity(alt))}" loading="lazy"></a>`
            + `<figcaption><b>Figure ${figures}.</b> ${inline(unentity(caption))}</figcaption></figure>\n`;
        }
        // The page's description: the first paragraph under "Overview", or
        // else the first one that isn't a label line.
        const text = unentity(plain(toks)).replace(/\s+/g, ' ').trim();
        if (overview == null && section === 'overview' && text) overview = text;
        if (first == null && !label && text) first = text;
        return false; // marked's own <p>
      },
      // The docs carry no HTML on purpose, so anything that looks like a tag is
      // text: radio.md's "Receiver stopped: <reason>" must not vanish.
      html({ text }) {
        return esc(text);
      },
      link({ href, title: t, tokens: toks }) {
        // A link to this site's own address (the pages this script writes have no .md) stays on the site.
        const own = href === ORIGIN ? '' : href?.startsWith(`${ORIGIN}/`) ? href.slice(ORIGIN.length + 1) : null;
        const to = pageHref(own == null ? href : own === '' || own.startsWith('#') ? `./${own}` : own);
        const out = /^https?:/.test(to ?? '') ? ' rel="noopener"' : '';
        return `<a href="${esc(to)}"${t ? ` title="${esc(t)}"` : ''}${out}>${this.parser.parseInline(toks)}</a>`;
      },
      // A date in a table never breaks at its hyphens.
      tablecell(token) {
        const type = token.header ? 'th' : 'td';
        const content = this.parser.parseInline(token.tokens)
          .replace(/(^|>)([^<]+)/g, (m, open, txt) => open + txt.replace(/\b(\d{4}-\d{2}-\d{2})\b/g, '<span class="nowrap">$1</span>'));
        return `${token.align ? `<${type} align="${token.align}">` : `<${type}>`}${content}</${type}>\n`;
      },
      // A recording or a source file named in the text opens in the repository.
      codespan({ text }) {
        const shown = unentity(text);
        const href = pathHref(shown);
        const code = `<code>${esc(shown)}</code>`;
        return href ? `<a class="path" href="${esc(href)}">${code}</a>` : code;
      },
    },
  });
  // Wide tables scroll sideways inside their own box on a phone.
  const body = marked.parse(stripFrontMatter(src))
    .replace(/<table>/g, '<div class="table-wrap"><table>')
    .replace(/<\/table>/g, '</table></div>');
  return { title: title ?? name, description: clip(overview ?? first ?? ''), body, meta, toc };
}

// ---------------------------------------------------------------------------
// Page shell

/** ?v=<content hash> on every local asset a page names, so a changed file is
 *  never served from a stale cache under its old name. */
function versioned(html, hashes) {
  return html.replace(/(href|src|content|data-search)="((?:https:\/\/kat\.karazajac\.io\/)?)(style\.css|app\.js|site\.js|search\.json|logo\.svg|og\.png|img\/[^"?#]+)"/g,
    (m, attr, origin, path) => (hashes.has(path) ? `${attr}="${origin}${path}?v=${hashes.get(path)}"` : m));
}

/** index.html's own header or footer, with its #section links pointed back at
 *  the landing page. */
function borrow(index, re) {
  const m = re.exec(index);
  if (!m) throw new Error(`index.html: no match for ${re}`);
  return m[0].replace(/href="#"/g, 'href="./"').replace(/href="#([^"]+)"/g, 'href="./#$1"');
}

const crumbs = (trail) => `<nav class="crumbs" aria-label="Breadcrumb">${trail.map(([href, text], i) =>
  `${i ? '<span aria-hidden="true">›</span>' : ''}${href ? `<a href="${href}">${esc(text)}</a>` : `<span>${esc(text)}</span>`}`).join('')}</nav>`;

function shell({ file, title, description, main, type = 'article' }, parts) {
  const url = `${ORIGIN}/${file}`;
  return `<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>${esc(title)} · KAT</title>
<meta name="description" content="${esc(description)}">
<link rel="canonical" href="${url}">
<meta property="og:title" content="${esc(title)}">
<meta property="og:description" content="${esc(description)}">
<meta property="og:type" content="${type}">
<meta property="og:url" content="${url}">
<meta property="og:site_name" content="KAT — Keyfob Analysis Toolkit">
<meta property="og:image" content="${ORIGIN}/og.png">
<meta property="og:image:width" content="1200">
<meta property="og:image:height" content="630">
<meta name="twitter:card" content="summary_large_image">
<meta name="twitter:image" content="${ORIGIN}/og.png">
<meta name="theme-color" content="#ffffff" media="(prefers-color-scheme: light)">
<meta name="theme-color" content="#131416" media="(prefers-color-scheme: dark)">
<link rel="icon" type="image/svg+xml" href="logo.svg">
<link rel="stylesheet" href="style.css">
<script src="site.js" data-search="search.json" defer></script>
</head>
<body>

${parts.nav}

${main}

${parts.footer}

</body>
</html>
`;
}

const sideList = (title, items, here) => (items.length ? `<div class="side-block"><h2>${esc(title)}</h2><ul>${items.map(([href, text]) =>
  `<li><a href="${href}"${href === here ? ' aria-current="page"' : ''}>${esc(text)}</a></li>`).join('')}</ul></div>` : '');

const tocList = (toc, numbered = false) => (toc.length > 1 ? `<div class="side-block side-toc${numbered ? ' numbered' : ''}"><h2>On this page</h2><ul>${toc.map((t) =>
  `<li class="d${t.depth}"><a href="#${esc(t.id)}">${esc(t.text)}</a></li>`).join('')}</ul></div>` : '');

/** A page of the reference work: the list beside it, the trail above it, the article.
 *  `numbered`: a long page (a protocol, a guide) whose sections carry numbers, as a report's do. */
function wikiPage({ file, title, description, trail, side = '', lead = '', body, foot = '', wide = false, numbered = false }, parts) {
  const main = `<main class="doc wiki${wide ? ' wiki-wide' : ''}">
  <div class="container wiki-grid">
    <aside class="wiki-side" aria-label="Contents">
${side}
    </aside>
    <div class="wiki-main">
      ${crumbs(trail)}
      <article class="prose${numbered ? ' numbered' : ''}">
<h1>${esc(title)}</h1>
${lead}${body}      </article>
${foot}
    </div>
  </div>
</main>`;
  return shell({ file, title, description, main }, parts);
}

// ---------------------------------------------------------------------------
// A protocol's page

function infobox(page, r) {
  const list = byPage.get(page) ?? [];
  if (!list.length) return '';
  const main = list.find((p) => p.registered) ?? list[0];
  const others = list.filter((p) => p !== main);
  const uniq = (f) => [...new Set(list.map(f).filter(Boolean))];
  const groups = groupsOfPage(page);
  const caps = capsOfPage.get(page) ?? [];
  const bands = [...new Set(caps.filter((c) => c.frequency).map((c) => mhz(c.frequency)))].sort((a, b) => a - b);
  const fcc = fccOfPage(page);
  const row = (k, v, tip) => (v ? `<div><dt${tip ? ` title="${esc(tip)}"` : ''}>${k}</dt><dd>${v}</dd></div>` : '');
  const code = r.meta.find((m) => /^rust module/i.test(m.label));
  const ref = r.meta.filter((m) => !/^rust module/i.test(m.label));
  const presets = uniq((p) => p.presets.join(' '))[0]?.split(' ') ?? [];
  const pulses = uniq((p) => (p.te_short ? `${p.te_short} / ${p.te_long} µs` : null));
  const bits = uniq((p) => p.bits);
  const pictured = remotesOfPage(page).filter((x) => x.photos.length).sort(byInterest)[0];
  return `<aside class="infobox" aria-label="Facts about ${esc(main.name)}">
${pictured ? `<a class="infobox-img" href="${pictured.slug}.html" title="${esc(pictured.title)}"><img src="${esc(pictured.photos[0].thumb)}" ${thumbSize(pictured.photos[0])} alt="${esc(pictured.title)}"><span>${esc(pictured.short)}</span></a>` : ''}
<div class="infobox-title">${esc(main.name)}</div>
<div class="infobox-sub">${esc(KIND[main.category])}</div>
<dl>
${row('Makes', groups.length ? groups.map((g) => `<a href="${g.href}">${esc(g.short)}</a>`).join(', ') : esc(uniq((p) => p.make).join(', ')))}
${row('Also read here', others.length ? others.map((p) => esc(p.name)).join(', ') : '', 'Other names this page covers')}
${row('Also known as', uniq((p) => p.aliases.join(', ')).filter(Boolean).map(esc).join(', '))}
${row('Modulation', uniq((p) => RF[p.rf]).map(esc).join('; '))}
${row('Presets', presets.map((p) => `<code>${esc(p)}</code>`).join(' '), 'The Flipper presets KAT sends it with')}
${row('Recorded at', bands.length ? `${bands.slice(0, 6).join(', ')}${bands.length > 6 ? ', …' : ''} MHz` : '', 'The frequencies of the recordings KAT reads it from')}
${row('Line coding', uniq((p) => CODING[p.coding] ?? p.coding).map(esc).join(', '))}
${row('Pulses', pulses.slice(0, 2).map(esc).join('; '), 'The short and the long pulse the decoder is built around')}
${row('Frame', bits.length ? `${bits.slice(0, 3).join(', ')} bits` : '', 'The shortest frame the decoder takes')}
${row('Code', uniq((p) => p.encryption).slice(0, 3).map(esc).join('; '))}
${row('In KAT', supportCell(main))}
${row('Recordings', caps.length ? `<a href="#recordings">${plural(caps.length, 'file')}</a>` : '<span class="dim">none in the library</span>')}
${row('FCC IDs', fcc.length ? `${fcc.slice(0, 6).map((i) => `<a href="remote-${anchor(i.id)}.html"><code>${esc(i.id)}</code></a>`).join(' ')}${fcc.length > 6 ? ` <a href="#fcc-ids">+${fcc.length - 6}</a>` : ''}` : '')}
${row('Source', code ? codeBreaks(code.html) : '')}
${ref.map((m) => row(esc(m.label), codeBreaks(m.html))).join('\n')}
</dl>
</aside>
`;
}

function protocolSections(page) {
  const out = [], toc = [];
  const caps = (capsOfPage.get(page) ?? []).slice().sort((a, b) => a.path.localeCompare(b.path));
  const own = new Set([page]);
  const frames = frameSection(page);
  if (frames) {
    out.push(frames);
    toc.push({ depth: 2, id: 'example-frames', text: 'Example frames' });
  }
  const fobs = remotesOfPage(page).filter((r) => r.photos.length).sort(byInterest);
  if (fobs.length) {
    out.push(`<h2 id="remotes">Remotes<a class="h-anchor" href="#remotes" aria-label="Link to this section">#</a></h2>
<p>Remotes tied to this protocol that the site has pictures of. Each opens its own page: the pictures, what is known of the hardware, and how sure the tie is.</p>
${remoteGrid(fobs.slice(0, 12))}`);
    toc.push({ depth: 2, id: 'remotes', text: 'Remotes' });
  }
  if (caps.length) {
    const frames = caps.reduce((n, c) => n + c.reads.filter((r) => r.entry?.page === page).reduce((m, r) => m + r.frames, 0), 0);
    const shown = caps.slice(0, 25), rest = caps.slice(25);
    out.push(`<h2 id="recordings">Recordings<a class="h-anchor" href="#recordings" aria-label="Link to this section">#</a></h2>
<p>KAT reads ${plural(frames, 'frame')} of this protocol from ${plural(caps.length, 'recording')} in the <a href="captures.html">library</a>. A file name opens the recording in the repository; the arrow downloads it.</p>
${captureTable(shown, { own, folder: true })}${rest.length ? `<details class="more"><summary>${plural(rest.length, 'more recording')}</summary>
${captureTable(rest, { own, folder: true })}</details>` : ''}`);
    toc.push({ depth: 2, id: 'recordings', text: 'Recordings' });
  }
  const fcc = fccOfPage(page);
  if (fcc.length) {
    out.push(`<h2 id="fcc-ids">FCC IDs<a class="h-anchor" href="#fcc-ids" aria-label="Link to this section">#</a></h2>
<p>Remotes whose FCC IDs are tied to this protocol, and how sure the tie is. An ID opens the remote's page. The <a href="fcc.html">FCC ID table</a> has them all, with the remotes of other protocols.</p>
${fccTable(fcc)}`);
    toc.push({ depth: 2, id: 'fcc-ids', text: 'FCC IDs' });
  }
  const fw = fwByProto.get(page) ?? [];
  if (fw.length) {
    out.push(`<h2 id="firmware">Firmware<a class="h-anchor" href="#firmware" aria-label="Link to this section">#</a></h2>
<p>Memory images of the car modules and fobs behind this protocol, sanitized before publication: no VINs, remote keys or fob IDs. <a href="firmware.html">Firmware</a> lists every image KAT publishes.</p>
${fwTable(fw)}`);
    toc.push({ depth: 2, id: 'firmware', text: 'Firmware' });
  }
  return { html: out.join('\n'), toc };
}

function protocolPage(page, r, parts) {
  const groups = groupsOfPage(page);
  const list = byPage.get(page) ?? [];
  const gate = list.length && list.every((p) => p.category === 'Gate');
  const extra = protocolSections(page);
  const g = groups[0];
  const siblings = g ? g.pages.map((p) => [`${p}.html`, titles.get(p) ?? p]) : [];
  const trail = [['./', 'KAT'], ['protocols.html', 'Protocols'], ...(g ? [[g.href, g.short]] : gate ? [['makes.html#gate', 'Gate and garage remotes']] : [])];
  const side = tocList([...r.toc, ...extra.toc], true) + sideList(g ? g.short : '', siblings.slice(0, 40), `${page}.html`);
  return wikiPage({
    file: `${page}.html`, title: r.title, description: r.description, trail, side, numbered: true,
    lead: infobox(page, r),
    body: `${r.body}${extra.html}`,
    foot: docFoot(page, 'protocols.html', 'All protocols'),
  }, parts);
}

const docFoot = (page, back, backText) => `      <div class="doc-foot">
        <a href="${back}">← ${backText}</a>
        <span>This page is <a href="${REPO}/blob/main/docs/${page}.md">docs/${page}.md</a> in the KAT repository${byPage.has(page) ? '; its facts and tables come from the program and its recordings' : ''}.</span>
      </div>`;

// ---------------------------------------------------------------------------

const args = process.argv.slice(2);
const redirect = args[0] === '--redirect';
const target = redirect ? (args[1] ?? '').replace(/\/+$/, '') : null;
if (redirect && !/^https:\/\/[^/]+$/.test(target)) {
  console.error('usage: node build.mjs [--redirect https://host]');
  process.exit(2);
}

const files = readdirSync(HERE).filter((f) => !SKIP.has(f) && !f.startsWith('.'));
const pages = files.filter((f) => f.endsWith('.md')).map((f) => f.slice(0, -3)).sort();
// Pages this script writes itself.
const made = ['protocols', 'makes', ...TAX.groups.map((g) => `make-${g.slug}`), 'captures', 'firmware', 'ecu_files',
  ...ECU_FILES.makes.map((m) => `ecu-files-${m.slug}`), 'fcc', 'coverage', 'guides',
  'remotes', 'chips', ...remotes.map((r) => r.slug), ...CHIPS.chips.map((c) => `chip-${c.key}`)];
const changelogSrc = join(HERE, '..', 'CHANGELOG.md');
if (existsSync(changelogSrc)) made.push('changelog');
for (const p of made) if (pages.includes(p)) throw new Error(`${p}.md would be overwritten by the page of that name this script writes`);

rmSync(OUT, { recursive: true, force: true });
mkdirSync(OUT, { recursive: true });

if (redirect) {
  writeFileSync(join(OUT, 'index.html'), redirectPage(`${target}/`));
  for (const p of [...pages, ...made]) writeFileSync(join(OUT, `${p}.html`), redirectPage(`${target}/${p}.html`));
  // Any other old address: GitHub Pages serves 404.html, which forwards the
  // same path, minus the /KAT project prefix, to the new host.
  writeFileSync(join(OUT, '404.html'), redirectPage(`${target}/`).replace(
    /<script>.*<\/script>/,
    `<script>location.replace(${JSON.stringify(target)} + location.pathname.replace(/^\\/KAT(?=\\/|$)/, '') + location.search + location.hash);</script>`));
  console.log(`dist/: ${pages.length + made.length + 2} pages forwarding to ${target}`);
  process.exit(0);
}

function redirectPage(to) {
  return `<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>KAT has moved</title>
<meta name="robots" content="noindex">
<link rel="canonical" href="${esc(to)}">
<script>location.replace(${JSON.stringify(to)} + location.hash);</script>
<meta http-equiv="refresh" content="0; url=${esc(to)}">
</head>
<body>
<p>KAT's site has moved to <a href="${esc(to)}">${esc(to.replace(/^https:\/\//, ''))}</a>.</p>
</body>
</html>
`;
}

// Static files go across as they are.
for (const f of files) if (!f.endsWith('.md')) cpSync(join(HERE, f), join(OUT, f), { recursive: true });

// Research report PDFs from the repo's ../reports/ (single source; built without the repo beside this
// folder, e.g. a bare site build, they are simply absent and the links 404 until the next full build).
mkdirSync(join(OUT, 'reports'), { recursive: true });
for (const r of REPORTS) {
  const pdf = join(HERE, '..', 'reports', r.dir, 'report.pdf');
  if (existsSync(pdf)) cpSync(pdf, join(OUT, 'reports', `${r.slug}.pdf`));
}

// The landing page links the changelog page. Built without the repository beside this folder there is
// none, and the links go to the file in the repository.
// Its {{placeholders}} are the numbers the site counts itself and the version the data was written by.
const fill = { ...counts, chips: CHIPS.chips.length, version: PROTO.version };
const index = ((src) => (made.includes('changelog') ? src : src.replaceAll('href="changelog.html"', `href="${REPO}/blob/main/CHANGELOG.md"`)))(
  readFileSync(join(HERE, 'index.html'), 'utf8')).replace(/\{\{(\w+)\}\}/g, (m, k) => (k in fill ? fill[k].toLocaleString('en-US') : m));
if (/\{\{\w+\}\}/.test(index)) throw new Error(`index.html: unknown placeholder ${/\{\{\w+\}\}/.exec(index)[0]}`);
const parts = {
  nav: borrow(index, /<nav class="nav">[\s\S]*?<\/nav>/),
  footer: borrow(index, /<footer class="footer">[\s\S]*?<\/footer>/),
};

// Every Markdown page, read once: a page's list of its neighbours needs their titles.
const rendered = new Map(pages.map((p) => [p, render(p, readFileSync(join(HERE, `${p}.md`), 'utf8'))]));
// install.md names the release's archives ("kat-v1.2.3-x86_64-linux.tar.gz"): a release that forgets to
// bump them fails here, not in a reader's shell.
if (pages.includes('install')) {
  const stale = [...readFileSync(join(HERE, 'install.md'), 'utf8').matchAll(/kat-v(\d+\.\d+\.\d+)-/g)].map((m) => m[1]).filter((v) => v !== PROTO.version);
  if (stale.length) throw new Error(`install.md names archives of ${[...new Set(stale)].join(', ')}; data/protocols.json says ${PROTO.version}`);
}
const short = (t) => t.replace(/ Protocol(?= \(|$)/, '').replace(/ \((?:rtl_433|FoxFW)[^)]*\)$/, '');
const titles = new Map([...rendered].map(([p, r]) => [p, short(r.title)]));
const html = new Map(); // file name -> page
const search = [];      // what site.js searches

const guideSide = (here) => sideList('Guides', GUIDES.filter((p) => rendered.has(p)).map((p) => [`${p}.html`, titles.get(p)]), here)
  + sideList('Reference', [['reports.html', 'Reports'], ['glossary.html', 'Glossary'], ['about.html', 'About this site'], ['team.html', 'About KAT'], ...(made.includes('changelog') ? [['changelog.html', 'Changelog']] : [])], here);
const ecuSide = (here) => sideList('ECUs', ECU.filter((p) => rendered.has(p)).map((p) => [`${p}.html`, titles.get(p)]), here);
const indexSide = (here) => sideList('Browse', [['protocols.html', 'Protocols'], ['makes.html', 'Makes'], ['remotes.html', 'Remotes'], ['chips.html', 'Chips'],
  ['ecu.html', 'ECUs'], ['captures.html', 'Recordings'], ['firmware.html', 'Firmware'], ['fcc.html', 'FCC IDs'], ['coverage.html', 'Coverage'], ['guides.html', 'Guides'], ['reports.html', 'Reports'], ['glossary.html', 'Glossary']], here);

// The families table on the ECU index page, from data/ecus.json (grouped by make). A family that has
// its own page links to it. Injected where ecu.md has the line `ECU_FAMILIES_TABLE`.
const ecuFamiliesTable = () => {
  const byMake = new Map();
  for (const f of ECUS.families) (byMake.get(f.make) ?? byMake.set(f.make, []).get(f.make)).push(f);
  const op = { 'calc-pin': 'Calculate PIN', repair: 'Repair', 'remove-immo': 'Remove immo', 'clear-immo': 'Clear immo', 'prepare-coding': 'Prepare for coding', program: 'Program', decode: 'Decode dump' };
  const cell = (f) => (f.page && rendered.has(f.page)) ? `<a href="${f.page}.html">${esc(f.ecu)}</a>` : esc(f.ecu);
  const rows = [...byMake].map(([make, fs]) => fs.map((f, i) =>
    `<tr>${i === 0 ? `<th rowspan="${fs.length}" scope="rowgroup">${esc(make)}</th>` : ''}<td>${cell(f)}</td><td>${esc(f.mcu === '—' ? '' : f.mcu)}</td><td>${esc(f.memory)}</td><td>${(f.operation || '').split(',').map((o) => op[o] ?? o).join(', ')}</td></tr>`).join('\n')).join('\n');
  return `<div class="table-wrap"><table class="ecu-families data"><thead><tr><th>Make</th><th>ECU</th><th>MCU</th><th>Memory</th><th>Operation</th></tr></thead><tbody>\n${rows}\n</tbody></table></div>`;
};

// The engine-ECU catalog on ecu_catalog.md, from data/ecu_catalog.json (grouped by supplier). A family
// links to the KAT PIN page that documents it. Injected where ecu_catalog.md has `ECU_CATALOG_TABLE`.
const ecuCatalogTable = () => {
  const bySup = new Map();
  for (const f of ECU_CATALOG.families) (bySup.get(f.supplier) ?? bySup.set(f.supplier, []).get(f.supplier)).push(f);
  const fam = (f) => {
    const name = (f.pin_page && rendered.has(f.pin_page)) ? `<a href="${f.pin_page}.html">${esc(f.family)}</a>` : esc(f.family);
    return f.note ? `<span title="${esc(f.note)}">${name}</span>` : name;
  };
  // The cars and ECUs of the tuning-file library with an ECU of the family: a link to the family on that page, by make.
  const cars = (f) => ECU_FILES.makes.reduce((n, m) => n + m.items.filter((it) => it.fam?.[f.family]).length, 0);
  const carsCell = (f) => (cars(f) ? `<a href="ecu_files.html#fam-${anchor(f.family)}">${cars(f)}</a>` : '<span class="dim">–</span>');
  const rows = [...bySup].map(([sup, fs]) => fs.map((f, i) =>
    `<tr id="fam-${anchor(f.family)}">${i === 0 ? `<th rowspan="${fs.length}" scope="rowgroup">${esc(sup)}</th>` : ''}<td>${fam(f)}</td><td>${esc(f.mcu)}</td><td>${esc(f.memory)}</td><td>${esc(f.years)}</td><td>${esc(f.pin)}</td><td>${esc(f.makes.join(', '))}</td><td class="num">${carsCell(f)}</td></tr>`).join('\n')).join('\n');
  return `<div class="table-wrap"><table class="ecu-families data"><thead><tr><th>Supplier</th><th>ECU family</th><th>MCU</th><th>Memory</th><th>Years</th><th>PIN</th><th>Makes seen</th><th class="num" title="Cars and ECUs of the ECU tuning-file library with an ECU of this family">Tuning files</th></tr></thead><tbody>\n${rows}\n</tbody></table></div>`;
};

for (const [p, r] of rendered) {
  if (byPage.has(p)) {
    html.set(`${p}.html`, protocolPage(p, r, parts));
    continue;
  }
  const guide = GUIDES.includes(p), ref = REFERENCE.includes(p), ecu = ECU.includes(p), ecuIndex = p === ECU_INDEX;
  const fwPage = FW_PAGES.includes(p);
  const trail = ecu
    ? (ecuIndex ? [['./', 'KAT']] : [['./', 'KAT'], ['ecu.html', 'ECUs']])
    : [['./', 'KAT'], guide ? ['guides.html', 'Guides'] : ref ? ['about.html', 'Reference'] : fwPage ? ['firmware.html', 'Firmware'] : ['protocols.html', 'Protocols']];
  const facts = r.meta.length ? `<aside class="infobox" aria-label="Facts"><div class="infobox-title">${esc(short(r.title))}</div><dl>
${r.meta.map((m) => `<div><dt>${esc(/^rust module/i.test(m.label) ? 'Source' : m.label)}</dt><dd>${codeBreaks(m.html)}</dd></div>`).join('\n')}
</dl></aside>\n` : '';
  // A page that firmware.json ties images to (a protocol known only from its firmware) lists them, as protocol pages do.
  const fw = fwByProto.get(p) ?? [];
  const toc = fw.length ? [...r.toc, { depth: 2, id: 'firmware', text: 'Firmware' }] : r.toc;
  const fwSection = fw.length ? `\n<h2 id="firmware">Firmware<a class="h-anchor" href="#firmware" aria-label="Link to this section">#</a></h2>
<p>Memory images behind this page. ${fw.every((e) => e.source === 'transpondery') ? 'They are factory renewal templates: they hold no keys, IDs or counters.' : 'Each was sanitized before publication.'} <a href="firmware.html">Firmware</a> lists every image KAT publishes.</p>
${fwTable(fw)}` : '';
  const body = (ecuIndex ? r.body.replace(/<p>ECU_FAMILIES_TABLE<\/p>/, ecuFamiliesTable())
    : p === 'ecu_catalog' ? r.body.replace(/<p>ECU_CATALOG_TABLE<\/p>/, ecuCatalogTable())
    : r.body) + fwSection;
  const sideFor = ecu ? ecuSide(`${p}.html`) : (guide || ref) ? guideSide(`${p}.html`) : indexSide(fwPage ? 'firmware.html' : '');
  html.set(`${p}.html`, wikiPage({
    file: `${p}.html`, title: r.title, description: r.description, trail, numbered: !ref,
    side: tocList(toc, !ref) + sideFor,
    lead: facts, body,
    foot: ecu
      ? docFoot(p, ecuIndex ? 'protocols.html' : 'ecu.html', ecuIndex ? 'All protocols' : 'ECU reference')
      : fwPage ? docFoot(p, 'firmware.html', 'Firmware catalog')
      : docFoot(p, guide || ref ? 'guides.html' : 'protocols.html', guide || ref ? 'All guides' : 'All protocols'),
  }, parts));
  search.push({ t: short(r.title), u: `${p}.html`, k: ecu ? 'ECU' : guide ? 'Guide' : ref ? 'Reference' : fwPage ? 'Firmware' : 'Page', d: r.description });
}

// Glossary terms are found by their own names.
if (rendered.has('glossary')) for (const t of rendered.get('glossary').toc.filter((t) => t.depth === 3)) search.push({ t: t.text, u: `glossary.html#${t.id}`, k: 'Glossary' });

// --- protocols.html
{
  const list = entries.slice().sort((a, b) => a.name.localeCompare(b.name, 'en', { sensitivity: 'base' }));
  const body = `<p class="lead">KAT has ${counts.decoders} decoders: ${counts.car} for car key fobs and alarm remotes and ${counts.gate} for gate, garage and home remotes. This table lists them under every name they show, ${list.length} rows in all, and each name opens the protocol's page.</p>
<p>The columns are the program's own facts, written out by KAT itself when the site is built: the line coding and modulation it expects, the short and long pulse its decoder is built around, the shortest frame it takes, and whether it can also send. A click on a column head sorts the table.</p>
${filterBox('Filter: a name, a make, “manchester”, “fm”, “encode”, “keeloq” …', 'protocol')}
${protocolTable(list)}
<p class="note">A decoder can read several kinds of frame and shows each under its own name (Kia V0's page is also Suzuki V0's and Honda V0's). ${list.length - list.filter((p) => p.registered).length} rows are protocols that are ported and kept in the source but not in the decoder list, as in the references they come from; MARELLI replays saved frames and decodes nothing. “Rec.” counts the files of the <a href="captures.html">recording library</a> KAT reads the protocol from.</p>
<p class="note"><strong>Notes, not decoders.</strong> rtl_433's <a href="ford_car_remote.html">Ford-CarRemote</a>, <a href="nidec_oucg8d.html">Nidec-OUCG8D and Honda-CarRemote</a> and <a href="akhan_100f14.html">Akhan-100F14</a> read the same frames as KAT's Ford V0, Honda V0 and Princeton, so KAT does not duplicate them; these pages map their fields. <strong>Ported, not enabled.</strong> <a href="audi.html">Audi</a>, <a href="mazda_infinity.html">Mazda Infinity</a>, <a href="hyundai.html">Hyundai</a> and <a href="land_rover_rke.html">Land Rover RKE</a> stay out of KAT's registry, as they stay out of the references, and <a href="markisol.html">Markisol</a> stays out because rtl_433 ships it disabled.</p>
`;
  html.set('protocols.html', wikiPage({
    file: 'protocols.html', title: 'Protocols', wide: true,
    description: `The ${counts.decoders} remote-control protocols KAT decodes in one table, with their line coding, modulation, pulse widths, frame length and code type.`,
    trail: [['./', 'KAT']], side: indexSide('protocols.html'), body,
  }, parts));
  for (const p of list) search.push({ t: p.name, u: `${p.page}.html`, k: 'Protocol', d: `${p.make} · ${CODING[p.coding] ?? p.coding}, ${RF_SHORT[p.rf]} · ${p.encryption}`, x: p.aliases.join(' ') });
}

// --- makes.html and a page per make
{
  const coverage = (g) => {
    const rows = COV.by_make.filter((m) => g.catalogue.includes(m.make));
    if (!rows.length) return null;
    const sum = (k) => rows.reduce((n, m) => n + m[k], 0);
    return { model_years: sum('model_years'), read: sum('some_remote_read'), likely: sum('likely_read'), blind: sum('recorded_no_data'), unread: sum('recorded_unread'), filed: sum('filing_only'), nothing: sum('nothing') };
  };
  const cards = TAX.groups.map((g) => `<a class="make-card" href="${g.href}">
<h3>${esc(g.title)}</h3>
<p>${esc(clip(g.blurb, 150))}</p>
<div class="make-stats"><span><b>${g.entries.length}</b> ${g.entries.length === 1 ? 'protocol' : 'protocols'}</span><span><b>${g.captures.length}</b> ${g.captures.length === 1 ? 'recording' : 'recordings'}</span><span><b>${g.fcc.length}</b> FCC IDs</span></div>
</a>`).join('\n');
  const gate = entries.filter((p) => p.category === 'Gate');
  const brands = new Map();
  for (const p of gate) (brands.get(p.make) ?? brands.set(p.make, []).get(p.make)).push(p);
  const gateRows = [...brands].sort((a, b) => a[0].localeCompare(b[0], 'en', { sensitivity: 'base' })).map(([make, list]) =>
    `<tr data-q="${esc(`${make} ${list.map((p) => p.name).join(' ')}`.toLowerCase())}"><td>${esc(make)}</td><td>${list.map((p) => pageLink(p)).join(', ')}</td><td>${esc([...new Set(list.map((p) => p.encryption))].join('; '))}</td></tr>`).join('\n');
  html.set('makes.html', wikiPage({
    file: 'makes.html', title: 'Makes', wide: true,
    description: 'Remote-control protocols, recordings and FCC IDs by car make, and the brands of gate, garage and home remotes.',
    trail: [['./', 'KAT']], side: indexSide('makes.html'),
    body: `<p class="lead">Car makers buy their remotes from suppliers, so one make sends several unrelated signals over the years and one signal turns up on several makes. Each page here collects what belongs to a make: the protocols, the recordings in the library, the FCC IDs of its remotes, and its fob and module firmware and ECU tuning files.</p>
<div class="make-grid">
${cards}
</div>
<h2 id="gate">Gate, garage and home remotes<a class="h-anchor" href="#gate" aria-label="Link to this section">#</a></h2>
<p>${plural(gate.length, 'protocol')} of ${brands.size} brands: gate and garage door openers, barriers, shutters and awnings, doorbells, alarm sensors and key finders. The recordings are in the <a href="captures.html#gates"><code>gates</code> folder</a> of the library.</p>
${filterBox('Filter brands and protocols', 'gate')}
<div class="table-wrap"><table class="data sortable"><thead><tr><th>Brand</th><th>Protocols</th><th>Code</th></tr></thead><tbody>
${gateRows}
</tbody></table></div>
`,
  }, parts));

  for (const g of TAX.groups) {
    const cov = coverage(g);
    const read = g.captures.filter((c) => c.reads.length).length;
    const pct = (n) => `${Math.round((100 * n) / cov.model_years)} %`;
    const toc = [];
    const h2 = (id, text) => { toc.push({ depth: 2, id, text }); return `<h2 id="${id}">${text}<a class="h-anchor" href="#${id}" aria-label="Link to this section">#</a></h2>`; };
    const facts = `<aside class="infobox" aria-label="Facts about ${esc(g.short)}">
<div class="infobox-title">${esc(g.short)}</div>
<dl>
<div><dt>Protocols</dt><dd>${g.entries.length}${g.entries.some((p) => p.encoder) ? ` <span class="dim">(${g.entries.filter((p) => p.encoder).length} with an encoder)</span>` : ''}</dd></div>
<div><dt>Recordings</dt><dd>${g.captures.length ? `${g.captures.length} <span class="dim">(${read} read)</span>` : '<span class="dim">none</span>'}</dd></div>
<div><dt>FCC IDs</dt><dd>${g.fcc.length || '<span class="dim">none tied yet</span>'}</dd></div>
${g.firmware.length ? `<div><dt>Firmware</dt><dd><a href="#firmware">${g.firmware.length}</a></dd></div>` : ''}
${g.ecuMakes.length ? `<div><dt>ECU files</dt><dd><a href="#ecu-files">${g.ecuMakes.reduce((n, m) => n + m.items.reduce((k, it) => k + it.files.length, 0), 0)}</a></dd></div>` : ''}
${cov ? `<div><dt title="Model-years of this make in North American parts catalogues whose remote KAT reads">Catalogue</dt><dd>${pct(cov.read)} read${cov.likely ? `, ${pct(cov.likely)} likely` : ''} <span class="dim">of ${cov.model_years} model-years</span></dd></div>` : ''}
${g.folders.length ? `<div><dt>Folders</dt><dd>${g.folders.map((f) => `<a class="path" href="${rec('tree', f)}"><code>${esc(f)}</code></a>`).join(' ')}</dd></div>` : ''}
</dl>
</aside>
`;
    const body = `<p class="lead">${esc(g.blurb)}</p>
${g.entries.length ? `${h2('protocols', 'Protocols')}
${protocolTable(g.entries, { make: false })}` : ''}
${g.captures.length ? `${h2('recordings', 'Recordings')}
<p>${plural(g.captures.length, 'file')} in the library, ${read} of which KAT reads. A file name opens the recording in the repository; the arrow downloads it.</p>
${captureTable(g.captures.slice().sort(byCar), { folder: g.folders.length > 1 || g.captures.some((c) => c.path.split('/').length > 2) })}` : ''}
${remotes.some((r) => r.groups.includes(g) && r.photos.length) ? `${h2('remotes', 'Remotes')}
<p>Remotes of this make the site has pictures of: the remote, its circuit board, what is known of its chips. <a href="remotes.html">All remotes</a>.</p>
${remoteGrid(remotes.filter((r) => !r.unit && r.groups.includes(g) && r.photos.length).sort(byInterest).slice(0, 18))}` : ''}
${g.fcc.length ? `${h2('fcc-ids', 'FCC IDs')}
<p>FCC IDs that parts catalogues list for this make's cars, the family of remotes each belongs to, and whether KAT reads it. How the ties were made is on the <a href="fcc.html">FCC ID page</a>.</p>
${fccTable(g.fcc.slice().sort((a, b) => b.model_years - a.model_years))}` : ''}
${g.firmware.length ? `${h2('firmware', 'Firmware')}
<p>${plural(g.firmware.length, 'image')} of this make's key fobs and car modules in the <a href="firmware.html">firmware library</a>: a file's name downloads it; how the images were prepared is on that page.</p>
${fwTable(g.firmware.slice().sort((a, b) => (a.kind === b.kind ? a.title.localeCompare(b.title) : a.kind === 'module' ? -1 : 1)), { source: true })}` : ''}
${g.ecuMakes.length ? `${h2('ecu-files', 'ECU tuning files')}
<p>Engine-ECU reads and maps of this make in the <a href="ecu_files.html">ECU tuning-file library</a>:</p>
<ul>${g.ecuMakes.map((m) => `<li><a href="ecu-files-${m.slug}.html">${esc(m.make)}</a>: ${plural(m.items.length, 'car or ECU', 'cars and ECUs')}, ${plural(m.items.reduce((n, it) => n + it.files.length, 0), 'file')}</li>`).join('\n')}</ul>` : ''}
${cov ? `${h2('coverage', 'Coverage')}
<p>North American parts catalogues list ${plural(cov.model_years, 'model-year')} of ${esc(g.short)} cars with a remote that has an FCC ID. By the best-known remote of each:</p>
<div class="table-wrap"><table class="data"><thead><tr><th>Read</th><th>Likely read</th><th>Recorded, no data</th><th>Recorded, not read</th><th>Filing read only</th><th>Nothing yet</th></tr></thead>
<tbody><tr><td>${cov.read} <span class="dim">${pct(cov.read)}</span></td><td>${cov.likely} <span class="dim">${pct(cov.likely)}</span></td><td>${cov.blind} <span class="dim">${pct(cov.blind)}</span></td><td>${cov.unread} <span class="dim">${pct(cov.unread)}</span></td><td>${cov.filed} <span class="dim">${pct(cov.filed)}</span></td><td>${cov.nothing} <span class="dim">${pct(cov.nothing)}</span></td></tr></tbody></table></div>
<p class="note">What the columns mean, and the limits of these figures, are on the <a href="coverage.html">coverage page</a>.</p>` : ''}
`;
    html.set(g.href, wikiPage({
      file: g.href, title: g.title, wide: true,
      description: clip(g.blurb),
      trail: [['./', 'KAT'], ['makes.html', 'Makes']],
      side: tocList(toc) + sideList('Makes', TAX.groups.map((x) => [x.href, x.short]), g.href),
      lead: facts, body,
    }, parts));
    search.push({ t: g.title, u: g.href, k: 'Make', d: `${plural(g.entries.length, 'protocol')}, ${plural(g.captures.length, 'recording')}`, x: g.tokens.join(' ') });
  }
}

// --- captures.html
{
  const sections = [...TAX.groups.filter((g) => g.captures.length).map((g) => ({ slug: g.slug, title: g.short, href: g.href, list: g.captures })),
    ...TAX.captures_only.map((g) => ({ slug: g.slug, title: g.title, href: null, list: CAPS.captures.filter((c) => g.folders.includes(c.folder)) }))].filter((s) => s.list.length);
  const filed = new Set(sections.flatMap((s) => s.list));
  const left = CAPS.captures.filter((c) => !filed.has(c));
  if (left.length) throw new Error(`recordings in no group: ${[...new Set(left.map((c) => c.folder))].join(', ')} (add the folder to data/taxonomy.json)`);
  const all = CAPS.captures;
  const isRead = (c) => c.reads.length > 0;
  const read = all.filter(isRead).length;
  const iq = all.filter((c) => c.type === 'iq');
  const bytes = all.reduce((n, c) => n + c.bytes, 0);
  const models = (list) => new Set(list.filter((c) => c.model).map((c) => `${c.make} ${c.model}`)).size;
  const toc = [{ depth: 2, id: 'by-make', text: 'By make' }];
  // The protocols a part of the library is read as, the most files first.
  const topProtocols = (list, n = 3) => {
    const files = new Map();
    for (const c of list) for (const r of new Set(c.reads.map((x) => x.protocol))) files.set(r, (files.get(r) ?? 0) + 1);
    const best = [...files].sort((a, b) => b[1] - a[1] || a[0].localeCompare(b[0])).slice(0, n);
    return best.map(([p]) => { const e = resolve(p); return e ? `<a href="${e.page}.html">${esc(p)}</a>` : esc(p); }).join(', ') + (files.size > n ? ` <span class="dim">+${files.size - n}</span>` : '');
  };
  const overview = `<div class="table-wrap"><table class="data sortable">
<thead><tr><th>Make</th><th class="num">Recordings</th><th class="num">Read by KAT</th><th class="num">Not read</th><th class="num">IQ</th><th class="num" title="Different models the file names give">Models</th><th>Read most as</th></tr></thead>
<tbody>
${sections.map((s) => {
    const r = s.list.filter(isRead).length, q = s.list.filter((c) => c.type === 'iq').length, m = models(s.list);
    return `<tr><td><a href="#${s.slug}">${esc(s.title)}</a></td><td class="num">${s.list.length}</td><td class="num">${r || '–'}</td><td class="num">${s.list.length - r || '–'}</td><td class="num">${q || '–'}</td><td class="num">${m || '–'}</td><td>${topProtocols(s.list) || '<span class="dim">–</span>'}</td></tr>`;
  }).join('\n')}
</tbody></table></div>`;
  const body = `<p class="lead">${plural(all.length, 'recording')} of real remotes, ${size(bytes)} in all, kept in <a href="${CAPS.repo}">KAT-Recordings</a>, KAT's recording library (KAT includes it as its <code>IMPORTS</code> folder): a folder for each make, the files named by year, make and model and what was pressed. KAT reads ${read} of them; what it reads from each is listed, and pinned by tests, so a change to a decoder that loses a frame is noticed.</p>
<p>Most files are Flipper Zero <code>.sub</code> files: <strong>RAW</strong> files hold the pulse widths the radio saw, <strong>key files</strong> one decoded frame. ${plural(iq.length, 'recording is an IQ capture', 'recordings are IQ captures')}: the radio's own samples, from a PortaPack or an RTL-SDR, zipped, with the centre frequency and sample rate in the file's name or in the PortaPack <code>.TXT</code> beside it. A file name opens the recording in the repository and the arrow downloads it. <code>kat --decode file.sub</code> prints what KAT reads from one, and the same for an unzipped IQ file; <a href="recording.html">Recording a remote</a> says how such files are made and why some hold no data.</p>
<h2 id="by-make">By make<a class="h-anchor" href="#by-make" aria-label="Link to this section">#</a></h2>
${overview}
<p class="note">“Models” counts the different models the file names give; a name that gives none (a remote named by its protocol, or by the person who recorded it) counts under its make. A recording can be read as more than one protocol.</p>
${filterBox('Filter: a file name, a car, a protocol …', 'recording', [['All', ''], ['Read by KAT', 'is_read'], ['Not read', 'is_unread'], ['IQ captures', 'is_iq'], ['Key files', 'is_key']])}
${sections.map((s) => {
    toc.push({ depth: 2, id: s.slug, text: `${s.title} (${s.list.length})` });
    return `<h2 id="${s.slug}">${s.href ? `<a class="plain" href="${s.href}">${esc(s.title)}</a>` : esc(s.title)} <span class="count">${s.list.length}</span><a class="h-anchor" href="#${s.slug}" aria-label="Link to this section">#</a></h2>
${captureTable(s.list.slice().sort(byCar), { folder: true, ids: true })}`;
  }).join('\n')}
<p class="note">Recordings KAT does not read are kept on purpose: they are what the next decoder is worked out from. Some hold no data at all, because the preset they were made with could not hold the remote's signal; <a href="unidentified_captures.html">Unread recordings</a> goes through each, and <a href="recording.html">Recording a remote</a> says which preset holds which remote.</p>
`;
  html.set('captures.html', wikiPage({
    file: 'captures.html', title: 'Recordings', wide: true,
    description: `${all.length} recordings of real car key fobs and gate remotes (Flipper .sub files and IQ captures), by make and model, with what KAT reads from each and a link to every file.`,
    trail: [['./', 'KAT']], side: tocList(toc) + indexSide('captures.html'), body,
  }, parts));
  for (const c of all) search.push({ t: c.name, u: `captures.html#${c.id}`, k: c.type === 'iq' ? 'IQ capture' : 'Recording', d: [c.car, c.reads.length ? c.reads.map((r) => r.protocol).join(', ') : 'nothing read'].filter(Boolean).join(' · '), x: `${c.folder} ${c.car}` });
}

// --- firmware.html: sanitized firmware and memory images of fobs and modules (data/firmware.json)
{
  const byMake = new Map();
  for (const e of FW.entries) (byMake.get(e.make) ?? byMake.set(e.make, []).get(e.make)).push(e);
  const makes = [...byMake.keys()].sort((a, b) => a.localeCompare(b));
  const files = FW.entries.flatMap((e) => e.files);
  const mods = FW.entries.filter((e) => e.kind === 'module'), fobs = FW.entries.filter((e) => e.kind === 'fob');
  const ecus = FW.entries.filter((e) => e.kind === 'ecu'), reads = FW.entries.filter((e) => e.kind === 'transponder');
  const toc = [{ depth: 2, id: 'prepared', text: 'How these were prepared' }, { depth: 2, id: 'sources', text: 'Sources' },
    ...makes.map((m) => ({ depth: 2, id: `fw-${anchor(m)}`, text: m })), { depth: 2, id: 'key-tool', text: 'Key-programmer tool data' }];
  const order = (a, b) => (a.kind === b.kind ? a.title.localeCompare(b.title) : a.kind === 'module' ? -1 : 1);
  const KT_KIND = { PublicImmo: 'IMMO & module library', BrushData: 'flash / clone data', CAS4ChangeData: 'CAS4 change data', bcpclone: 'BDC / CAS clone' };
  const KT_MAKE = { LandRover: 'Land Rover', GmChina: 'GM China', Bmw: 'BMW', bwm: 'BMW', gm: 'GM', test: 'test files' };
  const ktUrl = (rel) => `${KT.repo}/tree/${KT.branch}/${KT.folder}/${rel}`;
  const ktRows = KT.tools.flatMap((t) => t.groups.map((g) => {
    const seg = g.label.split('/'), last = seg[seg.length - 1];
    const make = KT_MAKE[last] ?? last, region = seg.length > 1 ? seg[0] : '';
    const kind = g.categories.map((c) => KT_KIND[c] ?? c).join(', ') || '–';
    return `<tr><td>${esc(t.tool)}</td><td><a href="${ktUrl(g.rel)}" title="Open the folder in KAT-Dumps">${esc(make)}</a>${region ? ` <span class="dim">${esc(region)}</span>` : ''}</td><td>${esc(kind)}</td><td class="num">${g.fileCount.toLocaleString('en-US')}</td><td class="num" data-v="${g.bytes}">${size(g.bytes)}</td></tr>`;
  })).join('\n');
  const ktSection = `<h2 id="key-tool">Key-programmer tool data<a class="h-anchor" href="#key-tool" aria-label="Link to this section">#</a></h2>
<p>Separate from the sanitized images above: the reference firmware and memory images that two commercial key-programmer tools — Autel's MaxiIM and Keydiy — carry built in for module renewal, all-keys-lost and cloning. ${KT.fileCount.toLocaleString('en-US')} files (${size(KT.bytes)}) from <a href="${esc(KT.source.url)}">${esc(KT.source.name)}</a>, rehosted as they were given, with nothing blanked: a tool's own library, not anyone's car. They are kept in <a href="${KT.repo}/tree/${KT.branch}/${KT.folder}"><code>key-tool-data/</code></a> of <a href="${KT.repo}">KAT-Dumps</a>; <a href="${KT.repo}/blob/${KT.branch}/${KT.folder}/MANIFEST.tsv"><code>MANIFEST.tsv</code></a> lists every file's size, SHA‑256 and original name. The eight Jaguar Land Rover RFA images above are drawn from this same Autel library.</p>
<div class="table-wrap"><table class="data sortable">
<thead><tr><th>Tool</th><th>Make</th><th>Kind</th><th class="num">Files</th><th class="num">Size</th></tr></thead>
<tbody>
${ktRows}
</tbody></table></div>`;
  const body = `<p class="lead">Firmware and memory images of key fobs, of the car modules that receive them, of engine ECUs and of key transponders: ${plural(mods.length, 'module')}, ${plural(fobs.length, 'fob')}, ${plural(ecus.length, 'ECU or immobiliser dump')} and ${plural(reads.length, 'transponder read')}, ${files.length} files (${size(files.reduce((n, f) => n + f.size, 0))}). They sit beside the protocols, pictures and recordings KAT already has, so a remote can be followed from the radio frame down to the code that makes it.</p>
<h2 id="prepared">How these were prepared<a class="h-anchor" href="#prepared" aria-label="Link to this section">#</a></h2>
<p>No published image leads to a car. A module image carries the car it came from, so before publication each is run through a sanitizer that blanks what could identify it: VINs are overwritten with <code>X</code>, remote keys and fob IDs with zero bytes, and so is anything a program image copies from the module's data. Where two cars' images of the same module exist, every byte that differs between them is blanked. A module whose layout is not mapped yet keeps only its structure and text. Engine-ECU and immobiliser dumps belong to no known car: with the VIN gone, their PINs and immobiliser codes are kept. The <em>Blanked</em> column says what was taken out of each image, and <code>data/firmware.json</code> gives the offset and length of every change. The files are kept in <a href="${DUMPS_REPO}/tree/main/firmware"><code>firmware/</code></a> of <a href="${DUMPS_REPO}">KAT-Dumps</a>, KAT's firmware library: a file's name here downloads it from there. Hover it for its SHA‑256.</p>
<p>The fobs' images are programs for NXP's MRK II core, whose instruction set NXP never published. <a href="mrk2.html">MRK II instruction set</a> gives KAT's decoding of it, with a disassembler and an emulator that runs a fob's firmware; <a href="renault_koleos.html">Renault Koleos</a> is a key read that way.</p>
<h2 id="sources">Sources<a class="h-anchor" href="#sources" aria-label="Link to this section">#</a></h2>
<ul>${Object.values(FW.sources).map((s) => `<li>${s.url ? `<a href="${esc(s.url)}">${esc(s.name)}</a>` : `<strong>${esc(s.name)}</strong>`}: ${esc(s.note)}</li>`).join('\n')}</ul>
${makes.map((m) => `<h2 id="fw-${anchor(m)}">${esc(m)}<a class="h-anchor" href="#fw-${anchor(m)}" aria-label="Link to this section">#</a></h2>
${fwTable(byMake.get(m).slice().sort(order), { ids: true, source: true })}`).join('\n')}
${ktSection}`;
  html.set('firmware.html', wikiPage({
    file: 'firmware.html', title: 'Firmware', wide: true,
    description: `${mods.length} car-module, ${fobs.length} key-fob and ${ecus.length} ECU firmware and memory images, sanitized, with their chips, radios and sources.`,
    trail: [['./', 'KAT']], side: tocList(toc) + indexSide('firmware.html'), body,
  }, parts));
  for (const e of FW.entries) search.push({ t: e.title, u: `firmware.html#${e.slug}`, k: 'Firmware', d: `${e.module}; ${e.chip}`, x: e.make });
  search.push({ t: 'Key-programmer tool data', u: 'firmware.html#key-tool', k: 'Firmware', d: `${KT.fileCount} Autel and Keydiy reference files`, x: 'autel keydiy maxiim immo clone tool as-is' });
}

// --- ecu_files.html and ecu-files-<make>.html: the ECU tuning-file library (data/ecu_files.json, written by
// scripts/ecu_library.py from a clone of KAT-Dumps). The files are kept in KAT-Dumps' ecu-files/ folder and are not
// copied into the site: each links there, as the recordings link to KAT-Recordings.
{
  const EF = ECU_FILES;
  const lib = (kind, path) => `${EF.repo}/${kind}/${EF.branch}/${repoPath(`${EF.folder}/${path}`)}`;
  const page = (m) => `ecu-files-${m.slug}.html`;
  const h2 = (id, text) => `<h2 id="${id}">${esc(text)}<a class="h-anchor" href="#${id}" aria-label="Link to this section">#</a></h2>`;
  const bytesOf = (it) => it.files.reduce((n, f) => n + f[1], 0);
  const famsOf = (it) => Object.keys(it.fam ?? {});
  // A row of nothing but "other" files (download counters, folder thumbnails) is not listed: they are in the folders.
  const shown = (it) => it.files.some((f) => f[2] !== 'o');
  for (const m of EF.makes) {
    m.rows = m.items.filter(shown);
    m.fileCount = m.items.reduce((n, it) => n + it.files.length, 0);
    m.bytes = m.items.reduce((n, it) => n + bytesOf(it), 0);
    // Rows whose names differ only in spacing or case share an anchor: number the repeats.
    const seen = new Set();
    for (const it of m.rows) {
      const base = `ef-${anchor(`${it.set ?? ''} ${it.name}`) || 'row'}`;
      let id = base;
      for (let n = 2; seen.has(id); n++) id = `${base}-${n}`;
      seen.add(id);
      it.id = id;
    }
  }
  const all = EF.makes.flatMap((m) => m.items);
  const allFiles = all.flatMap((it) => it.files);
  const bytes = all.reduce((n, it) => n + bytesOf(it), 0);
  const other = allFiles.filter((f) => f[2] === 'o').length, packed = allFiles.filter((f) => f[2] === 'p').length;
  const rowCount = EF.makes.reduce((n, m) => n + m.rows.length, 0);
  const url = (it, f) => lib('raw', f[0] ? `${it.path}/${f[0]}` : it.path);
  const fileLink = (it, f, text) => `<a href="${url(it, f)}" title="${esc(`${f[0] || it.name} · ${size(f[1])}`)}">${text}</a>`;
  const famCell = (it) => famsOf(it).map((f) => `<a href="ecu_catalog.html#fam-${anchor(f)}" title="${it.fam[f] === 'n' ? 'As its file names say' : 'As the ECU’s own text in the dump says'}">${esc(f)}</a>`).join('<br>') || '<span class="dim">–</span>';
  const PACKED = ' <span class="tag" title="Kept packed, as given: the archive is damaged in the source or locked with a password">packed</span>';
  const row = (it) => {
    const reads = it.files.filter((f) => f[2] === 'd' || f[2] === 'p'), photos = it.files.filter((f) => f[2] === 'i');
    const notes = it.files.filter((f) => f[2] === 'n'), rest = it.files.filter((f) => f[2] === 'o');
    const label = (f) => esc(f[0] || it.name);
    const name = it.dir ? `<a href="${lib('tree', it.path)}" title="Open the folder in KAT-Dumps">${esc(it.name)}</a>` : esc(it.name);
    const extra = [...photos.map((f, i) => fileLink(it, f, String(i + 1))), ...notes.map((f) => fileLink(it, f, label(f))),
      ...(rest.length ? [`<a class="dim" href="${it.dir ? lib('tree', it.path) : url(it, rest[0])}" title="${esc(rest.map((f) => f[0] || it.name).join(' · '))}">${plural(rest.length, 'other file')}</a>`] : [])];
    return `<tr id="${it.id}" data-q="${esc(`${it.set ?? ''} ${it.name} ${famsOf(it).join(' ')} ${it.from} ${it.files.map((f) => f[0]).join(' ')}`.toLowerCase())}">
<td>${name}<br><span class="dim">${[it.set ? esc(it.set) : '', esc(it.from)].filter(Boolean).join(' · ')}</span></td>
<td>${famCell(it)}</td>
<td class="file">${reads.map((f) => `${fileLink(it, f, label(f))}${f[2] === 'p' ? PACKED : ''} <span class="dim">${size(f[1])}</span>`).join('<br>') || '<span class="dim">–</span>'}</td>
<td>${extra.join(' ') || '<span class="dim">–</span>'}</td>
<td class="num" data-v="${bytesOf(it)}">${size(bytesOf(it))}</td></tr>`;
  };
  const trail = [['./', 'KAT'], ['ecu.html', 'ECUs'], ['ecu_files.html', 'ECU tuning files']];
  for (const m of EF.makes) {
    const body = `<p class="lead">${plural(m.rows.length, 'car or ECU', 'cars and ECUs')} with ${plural(m.fileCount, 'file')} (${size(m.bytes)}) of the <a href="ecu_files.html">ECU tuning-file library</a>, kept in <a href="${lib('tree', m.make)}"><code>ecu-files/${esc(m.make)}</code></a> of KAT-Dumps. A row is a car or an ECU as its collection had it, with the set it came in and the collection's name under it; a file's name downloads the file, a folder's name opens the folder.</p>
${filterBox('Filter: a car, an engine, an ECU family, a part number …', 'ecu-file')}
<div class="table-wrap"><table class="data sortable ecu-rows">
<thead><tr><th>Car / ECU</th><th>ECU family</th><th>Reads and maps</th><th>Photos, notes, other</th><th class="num">Size</th></tr></thead>
<tbody>
${m.rows.map(row).join('\n')}
</tbody></table></div>`;
    html.set(page(m), wikiPage({
      file: page(m), title: `ECU tuning files: ${m.make}`, wide: true,
      description: `${m.fileCount} ECU tuning files of ${m.rows.length} ${m.make} cars and ECUs: original reads, modified maps, photos and notes, as they were published.`,
      trail, side: indexSide('ecu.html'), body,
    }, parts));
    search.push({ t: `ECU tuning files: ${m.make}`, u: page(m), k: 'ECUs', d: `${plural(m.fileCount, 'file')} of ${plural(m.rows.length, 'car or ECU', 'cars and ECUs')}` });
    for (const it of m.rows) search.push({ t: it.name, u: `${page(m)}#${it.id}`, k: 'ECU files', d: [m.make, it.set].filter(Boolean).join(' · ') });
  }

  // The index: where the files come from, the makes, and the ECU families with the makes that have them.
  const famMakes = new Map();
  for (const m of EF.makes) for (const it of m.rows) for (const f of famsOf(it)) {
    const by = famMakes.get(f) ?? famMakes.set(f, new Map()).get(f);
    by.set(m, (by.get(m) ?? 0) + 1);
  }
  const families = ECU_CATALOG.families.map((f) => f.family).filter((f) => famMakes.has(f));
  const famCount = (f) => [...famMakes.get(f).values()].reduce((a, b) => a + b, 0);
  const topFams = (m) => {
    const c = new Map();
    for (const it of m.rows) for (const f of famsOf(it)) c.set(f, (c.get(f) ?? 0) + 1);
    return [...c].sort((a, b) => b[1] - a[1]).slice(0, 3).map(([f]) => f);
  };
  const filtered = (m, f) => `${page(m)}?q=${encodeURIComponent(f.toLowerCase())}`;
  const src = EF.sources;
  const toc = [{ depth: 2, id: 'where', text: 'Where they come from' }, { depth: 2, id: 'makes', text: 'By make' }, { depth: 2, id: 'families', text: 'By ECU family' }];
  const body = `<p class="lead">${plural(rowCount, 'car or ECU', 'cars and ECUs')} of ${plural(EF.makes.length, 'make')}, ${plural(allFiles.length, 'file')} (${size(bytes)}): original reads and modified maps of engine ECUs, with the photos, notes and tools that came with them. They are kept in <a href="${EF.repo}">KAT-Dumps</a>, KAT's firmware library, in <a href="${EF.repo}/tree/${EF.branch}/${EF.folder}"><code>ecu-files/</code></a>, a folder for each make: clone it for all of them, or open a make below.</p>
${h2('where', 'Where they come from')}
<p>Two collections of ECU tuning files that are public on the internet, rehosted as they were published, with nothing left out: a mirror of <a href="${esc(src.youyoukiller.url)}">${esc(src.youyoukiller.name)}</a> (${src.youyoukiller.date}) and the DUMPS collection, ${esc(src.DUMPS.note)} (${src.DUMPS.date}). The files are as they were, with their VINs and other data. The module and key-fob images on <a href="firmware.html">Firmware</a> are another matter: they came from people, not from the internet, and what could find their car is blanked.</p>
<ul>
<li>Every archive inside the collections, zip or rar and at any depth, is unpacked into a folder of its own name. The ${plural(packed, 'archive')} that are damaged in the source or locked with a password are kept packed, as given, and marked <span class="tag">packed</span>.</li>
<li>Car and ECU folders keep their names: only the make is put above them, with the makes' names made one (<em>Alfa</em> and <em>ALFA ROMEO</em> are Alfa Romeo). Where a collection sorted its files by theme first, the set's name stays under the make (<em>AUTO › ALFA</em>, <em>new EDC16 files › Audi +</em>). A car in both collections is there twice, marked <em>(DUMPS)</em> and <em>(youyoukiller)</em>. A folder of many files is listed folder by folder.</li>
<li><em>Volkswagen Group</em> and <em>PSA Group</em> hold what is known only by a group part number, <em>Various makes</em> what names no make (an ECU name, a DOS-era short name).</li>
<li>${plural(other, 'other file')} came with them: the DUMPS site's download counters (<code>.dlcnt</code>, a number each, beside the file it counted), folder thumbnails, shortcuts and two small DOS programs. A row counts its own; rows of nothing else are not listed.</li>
<li><a href="${EF.repo}/blob/${EF.branch}/${EF.folder}/MANIFEST.tsv"><code>MANIFEST.tsv</code></a> gives every file's size, SHA-256 and where it was in what was published, archive by archive.</li>
</ul>
<p>The ECU family of a read is given where its file names state it, or where the ECU wrote it into its own software (the family string of its identification); nothing is guessed from a file's size. Families link to <a href="ecu_catalog.html">Engine-ECU families</a>.</p>
${h2('makes', 'By make')}
<div class="table-wrap"><table class="data sortable">
<thead><tr><th>Make</th><th class="num">Cars and ECUs</th><th class="num">Files</th><th class="num">Size</th><th>ECU families seen most</th></tr></thead>
<tbody>
${EF.makes.map((m) => `<tr><td><a href="${page(m)}">${esc(m.make)}</a></td><td class="num">${m.rows.length.toLocaleString('en-US')}</td><td class="num">${m.fileCount.toLocaleString('en-US')}</td><td class="num" data-v="${m.bytes}">${size(m.bytes)}</td><td>${topFams(m).map((f) => `<a href="${filtered(m, f)}">${esc(f)}</a>`).join(', ') || '<span class="dim">–</span>'}</td></tr>`).join('\n')}
</tbody></table></div>
${h2('families', 'By ECU family')}
<p>The cars and ECUs with reads of each family, by make: a make's number opens its page filtered to the family.</p>
<div class="table-wrap"><table class="data">
<thead><tr><th>ECU family</th><th class="num">Cars and ECUs</th><th>Makes</th></tr></thead>
<tbody>
${families.map((f) => `<tr id="fam-${anchor(f)}"><td><a href="ecu_catalog.html#fam-${anchor(f)}">${esc(f)}</a></td><td class="num">${famCount(f)}</td><td>${[...famMakes.get(f)].sort((a, b) => b[1] - a[1]).map(([m, n]) => `${esc(m.make)} <a href="${filtered(m, f)}">${n}</a>`).join(', ')}</td></tr>`).join('\n')}
</tbody></table></div>`;
  html.set('ecu_files.html', wikiPage({
    file: 'ecu_files.html', title: 'ECU tuning files', wide: true,
    description: `${allFiles.length} ECU tuning files of ${rowCount} cars and ECUs of ${EF.makes.length} makes, by make: original reads, modified maps, photos and notes, as they were published.`,
    trail: [['./', 'KAT'], ['ecu.html', 'ECUs']], side: tocList(toc) + indexSide('ecu.html'), body,
  }, parts));
  search.push({ t: 'ECU tuning files', u: 'ecu_files.html', k: 'ECUs', d: `${plural(allFiles.length, 'file')} of ${plural(rowCount, 'car or ECU', 'cars and ECUs')}`, x: 'tuning winols ori mod bin' });
}

// --- fcc.html
{
  const tied = FCC.ids.filter((i) => i.protocols.length);
  const fams = FCC.families.map((f) => {
    const ids = FCC.ids.filter((i) => i.family === f.key);
    const protos = f.protocols.map((n) => byName.get(n)).filter(Boolean);
    return `<tr id="fam-${f.key}" data-q="${esc(`${f.title} ${f.signal} ${f.protocols.join(' ')} ${ids.map((i) => i.id).join(' ')}`.toLowerCase())}">
<td>${esc(f.title)}</td>
<td>${esc(f.signal)}</td>
<td>${protos.length ? protos.map((p) => pageLink(p)).join(', ') : '<span class="dim">–</span>'}</td>
<td>${status(f.status)} ${f.status === 'read' || f.status === 'likely' ? evidence(f.evidence) : ''}</td>
<td class="ids">${ids.slice(0, 8).map((i) => `<a href="#fcc-${anchor(i.id)}"><code>${esc(i.id)}</code></a>`).join(' ')}${ids.length > 8 ? ` <span class="dim">+${ids.length - 8}</span>` : ''}</td></tr>`;
  }).join('\n');
  const body = `<p class="lead">Every remote sold in the United States has an FCC ID, and behind the ID is a public filing with the remote's test report: its frequency, its modulation, often the length and timing of its transmission, and photos of its circuit board. This page ties those filings to KAT's protocols.</p>
<p>Of ${COV.catalogue.fcc_ids_known.toLocaleString('en-US')} car-remote FCC IDs collected from the remotes' makers, ${FCC.ids.length} are listed here: the ${FCC.ids.filter((i) => i.filing_read).length} whose filing was read, the other remotes of their families, and those a recording in the library or a protocol's source points to. ${tied.length} are tied to a protocol. How sure a tie is, is said beside it:</p>
<ul>
<li>${evidence('recording')} KAT reads a recording of a remote with this FCC ID.</li>
<li>${evidence('recording (the only remote listed for that car)')} KAT reads a recording of a car for which parts catalogues list this remote alone. Nobody has confirmed the remote's FCC ID.</li>
<li>${evidence('reference')} The source of the protocol (ProtoPirate, a Flipper firmware, rtl_433) names the FCC ID.</li>
<li>${evidence('signal')} The filing's figures (band, keying, bit time, burst length) match the protocol. No recording confirms it: read it as a pointer.</li>
</ul>
<h2 id="families">Remote families<a class="h-anchor" href="#families" aria-label="Link to this section">#</a></h2>
<p>FCC IDs that send the same signal, grouped. “What it sends” is taken from the filings and, where there are recordings, measured from them.</p>
${filterBox('Filter families: a maker, a protocol, an FCC ID …', 'family')}
<div class="table-wrap"><table class="data sortable"><thead><tr><th>Family</th><th>What it sends</th><th>Protocol</th><th>Status</th><th>FCC IDs</th></tr></thead><tbody>
${fams}
</tbody></table></div>
<h2 id="ids">FCC IDs<a class="h-anchor" href="#ids" aria-label="Link to this section">#</a></h2>
<p>An ID opens the remote's page, with pictures of its board and what its filing says. “Cars” are the makes and years North American parts catalogues list the remote for (hover for the models).</p>
${filterBox('Filter: an FCC ID, a maker, a car, a protocol …', 'fcc')}
${fccTable(FCC.ids)}
<p class="note">Limits. The car lists come from parts catalogues and carry their mistakes; years between the first and last a catalogue lists are filled in. A filing describes one sample on a test bench and seldom says how the bits are coded. Ties by signal match are a judgement made from numbers, not a decode. European, Asian and Australian remotes have no FCC ID and are not here.</p>
`;
  html.set('fcc.html', wikiPage({
    file: 'fcc.html', title: 'FCC IDs', wide: true,
    description: `${FCC.ids.length} FCC IDs of car remotes: what their filings say they send, the families of remotes they form, and the KAT protocol that reads each.`,
    trail: [['./', 'KAT']],
    side: tocList([{ depth: 2, id: 'families', text: 'Remote families' }, { depth: 2, id: 'ids', text: 'FCC IDs' }]) + indexSide('fcc.html'), body,
  }, parts));
  for (const i of FCC.ids) search.push({ t: i.id, u: `remote-${anchor(i.id)}.html`, k: 'Remote', d: `${titleCase(i.maker)}${i.makes.length ? ` · ${i.makes.join(', ')} ${i.years}` : ''}`, x: i.protocols.join(' ') });
}

// --- remotes.html, a page per remote, chips.html, a page per chip
{
  const units = remotes.filter((r) => r.unit);
  const real = remotes.filter((r) => !r.unit);
  const shown = real.filter((r) => r.photos.length).sort(byInterest);
  const rest = real.filter((r) => !r.photos.length && r.fcc);
  const own = remotes.filter((r) => !r.fcc && !r.fccId && r.photos.length);   // pictured by their owners
  const unpictured = remotes.filter((r) => !r.fcc && !r.photos.length);   // known from their firmware or a description only
  html.set('remotes.html', wikiPage({
    file: 'remotes.html', title: 'Remotes', wide: true,
    description: `${real.length} car remotes: pictures of the remote and its circuit board, the chips on it, what its FCC filing says about the signal, and the KAT protocol that reads it.`,
    trail: [['./', 'KAT']], side: tocList([{ depth: 2, id: 'pictured', text: 'With pictures' }, { depth: 2, id: 'others', text: 'Without pictures' }, ...(units.length ? [{ depth: 2, id: 'units', text: 'In the car, not remotes' }] : [])]) + indexSide('remotes.html'),
    body: `<p class="lead">The hardware behind the protocols: ${real.length} car remotes, ${shown.length} of them with pictures of the remote and its circuit board. Each has a page with what is known of it: the chips on the board, the frequency and modulation, what its FCC filing says about the signal, the cars it is sold for, and the KAT protocol that reads it.</p>
<p>${plural(own.length, 'remote')} here ${own.length === 1 ? 'was' : 'were'} photographed and recorded by ${own.length === 1 ? 'its owner' : 'their owners'}; the pictures of the others are from the internal photos of their FCC filings, which are public records. Remotes sold outside the United States have no FCC ID and are here only when an owner sent one in. The <a href="chips.html">chips</a> have pages of their own, and the <a href="fcc.html">FCC ID table</a> lists every remote by family.</p>
<h2 id="pictured">With pictures <span class="count">${shown.length}</span><a class="h-anchor" href="#pictured" aria-label="Link to this section">#</a></h2>
${filterBox('Filter: an FCC ID, a maker, a car, a protocol, a chip …', 'remote')}
${remoteGrid(shown)}
<h2 id="others">Without pictures <span class="count">${rest.length + unpictured.length}</span><a class="h-anchor" href="#others" aria-label="Link to this section">#</a></h2>
${unpictured.length ? `<p>Remotes KAT knows without a picture or an FCC filing:</p>
<ul>
${unpictured.map((r) => `<li><a href="${r.slug}.html">${esc(r.title)}</a>${r.maker ? ` <span class="dim">${esc(r.maker)}</span>` : ''}</li>`).join('\n')}
</ul>` : ''}
<p>Remotes whose filing has no public internal photos, or was not read yet.</p>
${fccTable(rest.map((r) => r.fcc))}
${units.length ? `<h2 id="units">In the car, not remotes <span class="count">${units.length}</span><a class="h-anchor" href="#units" aria-label="Link to this section">#</a></h2>
<p>Parts installed in the car, not carried: the Smart Unit, the SSU and the LF control unit (LFU) of the smart
keyless systems Mitsubishi Electric filed for Mazda, which call the key over the low-frequency link (the filings:
“installed in vehicles”); a DENSO Korea body unit with the keyless receiver, filed as “IBU KEYLESS”; and a Minebea
immobilizer ring antenna filed as “Integrate Immobilizer System with RKE”. Parts catalogues list them for the same
cars as the keys, so they are in the FCC data; they are not counted as remotes above. Each has a page with its
filing's internal photos.</p>
${fccTable(units.map((r) => r.fcc))}` : ''}
`,
  }, parts));
  for (const r of remotes) html.set(`${r.slug}.html`, remotePage(r, parts));
  for (const r of remotes.filter((x) => !x.fcc)) search.push({ t: r.title, u: `${r.slug}.html`, k: 'Remote', d: [r.maker, r.entries.map((e) => e.name).join(', ')].filter(Boolean).join(' · ') });

  const rows = CHIPS.chips.map((c) => {
    const n = remotesOfChip(c.key).length;
    return `<tr data-q="${esc(`${c.name} ${c.maker} ${c.kind}`.toLowerCase())}"><td><a href="chip-${c.key}.html">${inline(c.name)}</a></td><td>${orDash(c.maker)}</td><td>${esc(c.kind)}</td>
<td>${c.datasheet ? `<a href="${esc(c.datasheet.url)}" rel="noopener">PDF</a>` : '<span class="dim">–</span>'}</td><td class="num" data-v="${n}">${n || ''}</td></tr>`;
  }).join('\n');
  html.set('chips.html', wikiPage({
    file: 'chips.html', title: 'Chips', wide: true,
    description: `The chips in car remotes: ${CHIPS.chips.length} transmitters, key controllers, encoders and transponders seen on a remote's board or named in its FCC filing, with data sheets where they are public.`,
    trail: [['./', 'KAT'], ['remotes.html', 'Remotes']], side: indexSide('chips.html'),
    body: `<p class="lead">A remote is a few parts: a controller that makes the code, a transmitter (often in the same chip), a crystal or SAW resonator that sets the frequency, and in a key a transponder for the immobiliser. This table lists the chips seen on the boards of the <a href="remotes.html">remotes</a> or named in their FCC filings.</p>
<p>Makers of car access chips seldom publish data sheets, and filings keep schematics confidential, so the list is short and a chip is often known by the marking on its package alone. A data sheet is linked where the maker or a distributor offers one.</p>
${filterBox('Filter chips', 'chip')}
<div class="table-wrap"><table class="data sortable"><thead><tr><th>Chip</th><th>Maker</th><th>Kind</th><th>Data sheet</th><th class="num">Remotes</th></tr></thead><tbody>
${rows}
</tbody></table></div>
`,
  }, parts));
  for (const c of CHIPS.chips) {
    html.set(`chip-${c.key}.html`, chipPage(c, parts));
    search.push({ t: c.name.replace(/`/g, ''), u: `chip-${c.key}.html`, k: 'Chip', d: [c.maker, c.kind].filter(Boolean).join(' · ') });
  }
}

// --- coverage.html
{
  const t = COV.totals;
  const pct = (n, of = t.model_years) => `${Math.round((100 * n) / of)} %`;
  const head = [['KAT reads the remote', t.some_remote_read, 'A recording of the car is read, or the protocol’s source names the remote'],
    ['KAT probably reads it', t.likely_read, 'The filing’s figures match a protocol; no recording confirms it'],
    ['Recorded, but the recordings hold no data', t.recorded_no_data, 'The preset the recording was made with could not hold the signal'],
    ['Recorded, nothing read', t.recorded_unread, 'A recording exists and no decoder reads it'],
    ['FCC filing read, no usable recording', t.filing_only, 'The filing of the remote, or of another remote of its family, was read'],
    ['Nothing yet', t.nothing, '']];
  const makes = COV.by_make.filter((m) => m.model_years >= 8).map((m) => {
    const g = TAX.groups.find((x) => x.catalogue.includes(m.make));
    return `<tr><td>${g ? `<a href="${g.href}">${esc(m.make)}</a>` : esc(m.make)}</td><td class="num">${m.model_years}</td>
<td class="num" data-v="${m.some_remote_read / m.model_years}">${pct(m.some_remote_read, m.model_years)}</td><td class="num" data-v="${m.likely_read / m.model_years}">${pct(m.likely_read, m.model_years)}</td>
<td class="num" data-v="${m.recorded_no_data / m.model_years}">${pct(m.recorded_no_data, m.model_years)}</td><td class="num" data-v="${m.recorded_unread / m.model_years}">${pct(m.recorded_unread, m.model_years)}</td>
<td class="num" data-v="${m.filing_only / m.model_years}">${pct(m.filing_only, m.model_years)}</td><td class="num" data-v="${m.nothing / m.model_years}">${pct(m.nothing, m.model_years)}</td></tr>`;
  }).join('\n');
  const gaps = COV.gaps.slice(0, 40).map((g) => `<tr data-q="${esc(`${g.id} ${g.maker} ${g.makes.join(' ')} ${g.models}`.toLowerCase())}">${fccCell(g.id)}
<td>${orDash(titleCase(g.maker))}</td><td>${orDash(g.frequency)}</td>
<td title="${esc(g.models)}">${esc(g.makes.join(', '))} <span class="dim">${esc(g.years)}</span></td>
<td class="num">${g.model_years}</td><td>${status(g.status, g)}</td></tr>`).join('\n');
  const body = `<p class="lead">How much of what is on the road does KAT read? This page counts it for North America, where every remote has an FCC ID and parts catalogues say which cars each remote fits: ${COV.catalogue.fcc_ids_with_cars} remotes, ${t.model_years.toLocaleString('en-US')} model-years (a make, a model and a year).</p>
<h2 id="headline">By model-year<a class="h-anchor" href="#headline" aria-label="Link to this section">#</a></h2>
<p>Each model-year counts once, by the best-known of the remotes listed for it.</p>
<div class="table-wrap"><table class="data"><thead><tr><th>Status</th><th class="num">Model-years</th><th class="num">Share</th><th></th></tr></thead><tbody>
${head.map(([label, n, tip]) => `<tr><td${tip ? ` title="${esc(tip)}"` : ''}>${label}</td><td class="num">${n.toLocaleString('en-US')}</td><td class="num">${pct(n)}</td><td class="bar"><span style="width:${(100 * n / t.model_years).toFixed(1)}%"></span></td></tr>`).join('\n')}
</tbody></table></div>
<h2 id="makes">By make<a class="h-anchor" href="#makes" aria-label="Link to this section">#</a></h2>
<p>Makes with at least eight model-years in the catalogues.</p>
<div class="table-wrap"><table class="data sortable"><thead><tr><th>Make</th><th class="num">Model-years</th><th class="num">Read</th><th class="num">Likely</th><th class="num">No data</th><th class="num">Not read</th><th class="num">Filing only</th><th class="num">Nothing</th></tr></thead><tbody>
${makes}
</tbody></table></div>
<h2 id="wanted">Wanted: recordings of these remotes<a class="h-anchor" href="#wanted" aria-label="Link to this section">#</a></h2>
<p>The remotes KAT does not read yet, by the number of model-years each would add. A recording of any of them, made as <a href="recording.html">Recording a remote</a> describes, is the first step to a decoder; the <a href="${REPO}/issues">issue tracker</a> takes them.</p>
${filterBox('Filter: an FCC ID, a maker, a car …', 'wanted')}
<div class="table-wrap"><table class="data sortable"><thead><tr><th>FCC ID</th><th>Maker</th><th>Band</th><th>Cars</th><th class="num">Model-years</th><th>Status</th></tr></thead><tbody>
${gaps}
</tbody></table></div>
<h2 id="limits">How to read this<a class="h-anchor" href="#limits" aria-label="Link to this section">#</a></h2>
<ul>
<li>The set of cars is what North American parts catalogues list for each FCC ID. It is incomplete and has catalogue noise; years between the first and last a catalogue lists for a remote are filled in.</li>
<li>Hyundai Mobis keys have no car lists in that source, so Kia and Hyundai are under-counted.</li>
<li>European, Asian and Australian cars are not in this count at all, though many of KAT's protocols and recordings are of them.</li>
<li>“Read” means a recording of that car is read, or the protocol's source names the remote. “Likely” means the FCC filing's figures match a protocol and no recording confirms it.</li>
</ul>
`;
  html.set('coverage.html', wikiPage({
    file: 'coverage.html', title: 'Coverage', wide: true,
    description: `Of ${t.model_years.toLocaleString('en-US')} North American model-years with a remote that has an FCC ID, KAT reads ${pct(t.some_remote_read)}: the count by make, and the remotes still wanted.`,
    trail: [['./', 'KAT']],
    side: tocList([{ depth: 2, id: 'headline', text: 'By model-year' }, { depth: 2, id: 'makes', text: 'By make' }, { depth: 2, id: 'wanted', text: 'Wanted recordings' }, { depth: 2, id: 'limits', text: 'How to read this' }]) + indexSide('coverage.html'), body,
  }, parts));
}

// --- guides.html
{
  const item = (p) => (rendered.has(p) ? `<a class="guide-card" href="${p}.html"><h3>${esc(titles.get(p))}</h3><p>${esc(clip(rendered.get(p).description, 190))}</p></a>` : '');
  html.set('guides.html', wikiPage({
    file: 'guides.html', title: 'Guides', wide: true,
    description: 'How KAT receives, decodes and sends, how recordings are made, and the reference pages of the site.',
    trail: [['./', 'KAT']], side: indexSide('guides.html'),
    body: `<p class="lead">How KAT works and how to use it: the receive chain and the radios, sending, the tools for a signal KAT does not know, and how the recordings in the library are made.</p>
<div class="guide-grid">
${GUIDES.map(item).join('\n')}
</div>
<h2 id="reference">Reference<a class="h-anchor" href="#reference" aria-label="Link to this section">#</a></h2>
<div class="guide-grid">
${REFERENCE.map(item).join('\n')}
${made.includes('changelog') ? '<a class="guide-card" href="changelog.html"><h3>Changelog</h3><p>What changed in each release of KAT, newest first.</p></a>' : ''}
</div>
`,
  }, parts));
}

// --- changelog.html, when the repository is beside this folder
if (made.includes('changelog')) {
  // A report is reports/<dir>/report.pdf in the repo and reports/<slug>.pdf on the site.
  const r = render('changelog', readFileSync(changelogSrc, 'utf8').replace(/\]\(docs\/([\w-]+)\.md/g, ']($1.md').replace(/\]\(README\.md/g, `](${REPO}/blob/main/README.md`)
    .replace(/\]\(reports\/([\w-]+)\/report\.pdf/g, (m, dir) => { const rep = REPORTS.find((x) => x.dir === dir); return rep ? `](reports/${rep.slug}.pdf` : m; }));
  const toc = r.toc.filter((t) => t.depth === 2).slice(0, 30);
  html.set('changelog.html', wikiPage({
    file: 'changelog.html', title: 'Changelog',
    description: 'What changed in each release of KAT, the Keyfob Analysis Toolkit, newest first.',
    // A reference page like the glossary (the side list, the Guides page and the search file it there).
    trail: [['./', 'KAT'], ['about.html', 'Reference']], side: tocList(toc) + guideSide('changelog.html'), body: r.body,
    foot: `      <div class="doc-foot"><a href="guides.html">← All guides</a><span>This page is <a href="${REPO}/blob/main/CHANGELOG.md">CHANGELOG.md</a> in the KAT repository.</span></div>`,
  }, parts));
  search.push({ t: 'Changelog', u: 'changelog.html', k: 'Reference', d: 'What changed in each release' });
}

for (const [f, t, d] of [['protocols.html', 'Protocols', 'Every protocol in one table'], ['makes.html', 'Makes', 'By car make and gate brand'], ['captures.html', 'Recordings', 'The library of .sub recordings'],
  ['fcc.html', 'FCC IDs', 'Filings tied to protocols'], ['coverage.html', 'Coverage', 'What KAT reads, and what is wanted'], ['guides.html', 'Guides', 'How KAT works'],
  ['remotes.html', 'Remotes', 'Pictures, boards and filings of the remotes'], ['chips.html', 'Chips', 'The chips in the remotes'],
  ['firmware.html', 'Firmware', 'Firmware and memory images of fobs and modules']]) search.push({ t, u: f, k: 'Index', d });

// ---------------------------------------------------------------------------
// Write

writeFileSync(join(OUT, 'search.json'), JSON.stringify(search));
const hashes = new Map();
const hashFile = (rel, dir = HERE) => hashes.set(rel, createHash('sha256').update(readFileSync(join(dir, rel))).digest('hex').slice(0, 10));
for (const f of ['style.css', 'site.js', 'logo.svg', 'og.png']) if (existsSync(join(HERE, f))) hashFile(f);
hashFile('search.json', OUT);
const walk = (rel) => readdirSync(join(HERE, rel), { withFileTypes: true }).flatMap((e) => (e.isDirectory() ? walk(`${rel}/${e.name}`) : [`${rel}/${e.name}`]));
if (existsSync(join(HERE, 'img'))) for (const f of walk('img')) hashFile(f);

writeFileSync(join(OUT, 'index.html'), versioned(index, hashes));
for (const [f, page] of html) writeFileSync(join(OUT, f), versioned(page, hashes));

// The server answers a missing address with this page (Caddy's handle_errors).
// <base> makes its links work at any depth, /a/b included.
const notFound = shell({
  file: '404.html', title: 'No page here', description: 'That address is not part of the KAT site.',
  main: `<main class="doc"><div class="container doc-inner"><article class="prose">
<h1>No page here</h1>
<p>That address isn't part of KAT's site. The <a href="protocols.html">protocol table</a> links every
protocol's page, the <a href="captures.html">recordings</a> and <a href="fcc.html">FCC IDs</a> have tables of their own, and
<a href="guides.html">the guides</a> cover the rest. The search box above finds a page by name.</p>
</article></div></main>`,
}, parts)
  .replace('<head>\n', '<head>\n<base href="/">\n<meta name="robots" content="noindex">\n')
  .replace(/<link rel="canonical"[^>]*>\n/, '');
writeFileSync(join(OUT, '404.html'), versioned(notFound, hashes));

// For search engines, and for checking which commit is live.
const urls = ['', ...[...html.keys()].sort()];
writeFileSync(join(OUT, 'sitemap.xml'), `<?xml version="1.0" encoding="UTF-8"?>
<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9">
${urls.map((u) => `  <url><loc>${ORIGIN}/${u}</loc></url>`).join('\n')}
</urlset>
`);
writeFileSync(join(OUT, 'robots.txt'), `User-agent: *\nAllow: /\n\nSitemap: ${ORIGIN}/sitemap.xml\n`);
let commit = null;
try { commit = execFileSync('git', ['rev-parse', 'HEAD'], { cwd: HERE, encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] }).trim(); } catch { /* not a checkout */ }
writeFileSync(join(OUT, 'build.json'), JSON.stringify({ commit, built: new Date().toISOString(), pages: html.size, kat: PROTO.version }) + '\n');

console.log(`dist/: index.html and ${html.size} pages (${pages.length} from Markdown), ${search.length} search entries`);
