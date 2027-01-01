"""The inspection report: what was found, where, with photos, the gas readings and the map, in one HTML file that opens anywhere
and prints on A4. It needs no internet and nothing beside it.

    notes.add('Crack in the wall', 'About 30 cm long', 'watch', (1.4, .2), ppm=120, jpeg=picture)
    page = notes.page('Pipe P7', 'One crack and one leak.', guide)
"""
import base64, html, math, pathlib, struct, time, zlib
import numpy as np
import nose, places

GRADES = {'urgent': ('Act now', '#B3261E'), 'watch': ('Keep an eye on it', '#B85300'), 'info': ('For information', '#455A64'), 'photo': ('Photo', '#455A64')}
MOST = 80                           # entries. More would not fit into one file that a phone can open
HERE = pathlib.Path(__file__).resolve().parent


class Notes:
    """everything since the map was begun"""
    def __init__(s): s.began, s.items, s.way, s.volts, s.simulated, s.metres = time.time(), [], [], [], False, 0.

    def walked(s, pose, volts=math.nan):
        x, y = pose[:2]
        if volts > 3: s.volts = [s.volts[0] if s.volts else volts, volts]
        if not s.way or (d := math.hypot(x - s.way[-1][0], y - s.way[-1][1])) > .08: s.metres += d if s.way else 0.; s.way.append((x, y))

    def add(s, title, details='', grade='info', at=(0., 0.), ppm=None, jpeg=None):
        """returns its number, or 0 if the report is full"""
        if len(s.items) >= MOST: return 0
        s.items.append(dict(title=str(title).strip()[:120] or 'Finding', details=str(details).strip()[:1500], grade=grade if grade in GRADES else 'info', x=float(at[0]), y=float(at[1]), ppm=ppm, jpeg=jpeg, when=time.time())); return len(s.items)

    def page(s, title='', summary='', guide=None):
        e = html.escape; clock = lambda t: time.strftime('%H:%M', time.localtime(t)); now = time.time(); real = [(n, i) for n, i in enumerate(s.items, 1) if i['grade'] != 'photo']; facts = [('Walked', f'{s.metres:.1f} m'), ('Time', f'{max(1, round((now - s.began) / 60))} min')]
        things, chart, drawn = [], '', ''
        if guide:
            with guide.lock: sure, past, spots, known, most, alarm = guide.map.sure.copy(), list(guide.air.past), list(guide.air.spots.values()), guide.known(often=8, sure=.7), guide.air.most, getattr(guide.air.m, 'alarm', 1000.)
            drawn, seen = _map(sure, s.way, spots, s.items); facts.append(('Floor seen', f'{seen:.1f} m²')); things = [(t['name'], t['x'], t['y']) for t in known]
            if most: facts.append(('Most gas', f'about {nose.about(most[2])} ppm')); chart = _chart(past, alarm)
        if s.volts: facts.append(('Battery', f'{s.volts[0]:.1f} to {s.volts[1]:.1f} V'))
        def entry(n, i):
            name, color = GRADES[i['grade']]; shot = f'<img src="data:image/jpeg;base64,{base64.b64encode(i["jpeg"]).decode()}" alt="What the robot saw at place {n}">' if i['jpeg'] else ''
            where = f'{abs(i["x"]):.1f} m {"ahead of" if i["x"] >= 0 else "behind"} the start, {abs(i["y"]):.1f} m to its {"left" if i["y"] >= 0 else "right"}, at {clock(i["when"])}' + (f'. Gas where it stood: about {nose.about(i["ppm"])} ppm' if i['ppm'] is not None else '')
            return f'<article{"" if shot else " class=plain"}>{shot}<div><h3><b style="background:{color}">{n}</b>{e(i["title"])}</h3>' + (f'<p class=grade style="color:{color}">{name}</p>' if i['grade'] != 'photo' else '') + (f'<p>{e(i["details"])}</p>' if i['details'] else '') + f'<p class=where>{where}</p></div></article>'
        count = {g: sum(i['grade'] == g for _, i in real) for g in ('urgent', 'watch')}; short = ' and '.join(t for t in (f'{count["urgent"]} to act on now' if count['urgent'] else '', f'{count["watch"]} to keep an eye on' if count['watch'] else '') if t); verdict = ('One finding' + (', to act on now' if count['urgent'] else ', to keep an eye on' if count['watch'] else '') if len(real) == 1 else f'{len(real)} findings' + (f': {short}' if short else '')) + '.' if real else 'No findings were written down.'
        photos = [(n, i) for n, i in enumerate(s.items, 1) if i['grade'] == 'photo']; rank = list(GRADES); real.sort(key=lambda q: rank.index(q[1]['grade'])); font = lambda f: base64.b64encode((HERE / 'fonts' / f).read_bytes()).decode()
        return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{e(title or 'Inspection report')}</title>
<style>
@font-face {{ font-family: B612; src: url(data:font/ttf;base64,{font('B612-Regular.ttf')}) }}
@font-face {{ font-family: B612; font-weight: 700; src: url(data:font/ttf;base64,{font('B612-Bold.ttf')}) }}
* {{ box-sizing: border-box }}
body {{ margin: 0; background: #fff; color: #1B2429; font: 15px/1.5 B612, sans-serif }}
main {{ max-width: 860px; margin: 0 auto; padding: 32px 20px 48px }}
header {{ border-top: 10px solid #37474F; padding-top: 22px; position: relative }}
header::before {{ content: ''; position: absolute; top: -10px; left: 0; width: 120px; height: 10px; background: #FF7A1A }}
h1 {{ font-size: 30px; line-height: 1.2; margin: 0 0 4px }}
h2 {{ font-size: 19px; margin: 36px 0 12px }}
h3 {{ font-size: 16px; margin: 0 0 4px; display: flex; gap: 10px; align-items: flex-start }}
h3 b {{ flex: none; min-width: 24px; padding: 0 5px; border-radius: 12px; color: #fff; font-size: 13px; line-height: 24px; text-align: center }}
p {{ margin: 0 0 8px; max-width: 70ch }}
.date, .where, .hint {{ color: #546E7A }}
.where, .hint, .grade {{ font-size: 13px }}
.grade {{ font-weight: 700; margin-bottom: 4px }}
.sim {{ background: #FFF0E3; border-left: 4px solid #FF7A1A; padding: 10px 14px; margin: 18px 0 }}
.summary {{ font-size: 17px; margin: 18px 0 }}
dl {{ display: flex; flex-wrap: wrap; gap: 8px 36px; margin: 20px 0 0 }}
dt {{ font-size: 13px; color: #546E7A }} dd {{ margin: 0; font-weight: 700 }}
svg {{ display: block; width: 100%; height: auto }}
figure {{ margin: 0 }} figcaption {{ font-size: 13px; color: #546E7A; margin-top: 8px }}
article {{ display: grid; grid-template-columns: 300px 1fr; gap: 18px; padding: 16px 0; border-top: 1px solid #CFD8DC; break-inside: avoid }}
article.plain {{ grid-template-columns: 1fr }}
article img {{ width: 100%; border-radius: 4px; display: block }}
.photos {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(240px, 1fr)); gap: 16px }}
.photos article {{ grid-template-columns: 1fr; gap: 8px; border: 0; padding: 0; align-content: start }}
@media (max-width: 620px) {{ article {{ grid-template-columns: 1fr }} h1 {{ font-size: 24px }} }}
@media print {{ main {{ max-width: none; padding: 0 }} body {{ font-size: 11pt; -webkit-print-color-adjust: exact; print-color-adjust: exact }} figure, h2 {{ break-inside: avoid; break-after: avoid }} }}
</style></head><body><main>
<header><h1>{e(title or 'Inspection report')}</h1><p class="date">{time.strftime('%d %B %Y', time.localtime(s.began)).lstrip('0')}, {clock(s.began)} to {clock(now)}, by the robot Tarsus</p></header>
{'<p class="sim">This is from the <b>simulated</b> robot. Nothing here was measured at a real place.</p>' if s.simulated else ''}
<p class="summary">{e(summary.strip()) or verdict}</p>
<dl>{''.join(f'<div><dt>{a}</dt><dd>{b}</dd></div>' for a, b in facts)}</dl>
{f'<h2>Map</h2><figure>{drawn}<figcaption>Dark: walls and things in the way. White: floor it has seen. Thin line: its way. ' + ('Orange: gas, the larger the more. ' if spots else '') + 'The numbers are those below. The top is the direction it looked at the start.</figcaption></figure>' if drawn else ''}
{f'<h2>Findings</h2>{"".join(entry(n, i) for n, i in real)}' if real else ''}
{f'<h2>Gas along the way</h2><figure>{chart}</figure>' if chart else ''}
{f'<h2>Photos</h2><div class="photos">{"".join(entry(n, i) for n, i in photos)}</div>' if photos else ''}
{'<h2>Things it recognised</h2><p>' + e(', '.join(f'{n} ({x:.1f} m ahead, {abs(y):.1f} m {"left" if y >= 0 else "right"})' for n, x, y in things)) + '</p>' if things else ''}
<h2>How far to trust it</h2>
<p class="hint">{'Gas values are estimates from an MQ-4 sensor that is not calibrated. It is slow, and other gases and damp change it. They show where there is more gas and where there is less. <b>A low value does not show that a place is safe.</b> ' if chart else ''}Places come from the robot's own steps and its depth sensor, and can be off by 30 cm or more after a long walk. What the camera recognises can be wrong, and a language model may have written the texts. Check important findings on site.</p>
</main></body></html>"""


def _png(px):
    """rows of RGB to a PNG file. Written here because phones have no Pillow"""
    h, w, _ = px.shape; part = lambda k, d: struct.pack('>I', len(d)) + k + d + struct.pack('>I', zlib.crc32(k + d)); raw = b''.join(b'\0' + r.tobytes() for r in px); return b'\x89PNG\r\n\x1a\n' + part(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)) + part(b'IDAT', zlib.compress(raw, 9)) + part(b'IEND', b'')


def _map(sure, way, spots, items):
    """an SVG with the start's forward upwards, and the square metres of floor"""
    C, half = places.CELL, places.SIDE / 2; known = np.argwhere(sure != 0); seen = float((sure < -.3).sum() * C * C)
    if not len(known): known = np.array([[half - 20, half - 20], [half + 20, half + 20]], int)
    marks = np.array([(p[0] / C + half, p[1] / C + half) for p in [*way, *((i['x'], i['y']) for i in items)]] or [(half, half)]); lo = np.maximum(np.minimum(known.min(0), np.floor(marks.min(0))) - 6, 0).astype(int); hi = np.minimum(np.maximum(known.max(0), np.ceil(marks.max(0))) + 7, places.SIDE).astype(int)
    part = sure[lo[0]:hi[0], lo[1]:hi[1]][::-1, ::-1]; h, w = part.shape; px = np.empty((h, w, 3), np.uint8); px[:] = 0xDF, 0xE5, 0xE8; px[part < 0] = 255; px[part > .5] = 0x37, 0x47, 0x4F; k = 800 / w if w > h else min(800 / w, 620 / h); W, H = w * k, h * k
    on = lambda x, y: (k * (hi[1] - (y / C + half)), k * (hi[0] - (x / C + half))); out = [f'<svg viewBox="0 0 {max(W, 800):.0f} {H + 30:.0f}" role="img" aria-label="Map of the inspected place" font-family="B612, sans-serif"><g transform="translate({max(0, (800 - W) / 2):.0f} 0)"><image width="{W:.0f}" height="{H:.0f}" style="image-rendering:pixelated" href="data:image/png;base64,{base64.b64encode(_png(px)).decode()}"/>']
    top = max((p[2] for p in spots), default=1.)
    for x, y, p in sorted(spots, key=lambda q: q[2]):
        if p > 50: u, v = on(x, y); q = math.sqrt(p / max(top, 1000.)); out.append(f'<circle cx="{u:.0f}" cy="{v:.0f}" r="{3 + 15 * q:.1f}" fill="#FF7A1A" fill-opacity="{.10 + .22 * q:.2f}"/>')
    if len(way) > 1: out.append('<polyline fill="none" stroke="#546E7A" stroke-width="2" stroke-linejoin="round" points="' + ' '.join('%.0f,%.0f' % on(*p) for p in way) + '"/>')
    u, v = on(0, 0); out.append(f'<path d="M{u:.0f} {v - 11:.0f} l8 18 l-8 -5 l-8 5 z" fill="#1B2429"/><text x="{u + 12:.0f}" y="{v + 5:.0f}" font-size="13" fill="#1B2429" stroke="#fff" stroke-width="4" paint-order="stroke">Start</text>'); used = []
    for n, i in enumerate(items, 1):
        u, v = on(i['x'], i['y'])
        while any(math.hypot(u - a, v - b) < 23 for a, b in used): u += 24           # side by side instead of one on top of the other
        used.append((u, v)); out.append(f'<circle cx="{u:.0f}" cy="{v:.0f}" r="12" fill="{GRADES[i["grade"]][1]}" stroke="#fff" stroke-width="2"/><text x="{u:.0f}" y="{v + 4.5:.0f}" font-size="13" font-weight="700" text-anchor="middle" fill="#fff">{n}</text>')
    metre = k / C; out.append(f'</g><path d="M4 {H + 12:.0f} v6 h{metre:.0f} v-6" fill="none" stroke="#1B2429" stroke-width="2"/><text x="{metre + 14:.0f}" y="{H + 20:.0f}" font-size="13" fill="#1B2429">1 m</text></svg>'); return ''.join(out), seen


def _chart(past, alarm):
    """gas over time, as an SVG"""
    if len(past) < 3: return ''
    t, p = np.array(past).T; t = (t - t[0]) / 60; n = max(1, len(t) // 400); cut = len(t) // n * n; t, p = t[:cut].reshape(-1, n).mean(1), p[:cut].reshape(-1, n).max(1); end = max(float(t[-1]), .1); need = max(float(p.max()) * 1.08, alarm * 1.15 if p.max() > alarm / 2 else 0, 100.)
    step = next(k * 10 ** e for e in range(1, 6) for k in (1, 2, 5) if need / (k * 10 ** e) <= 5); high = step * math.ceil(need / step); W, H, L = 800, 240, 64; X = lambda v: L + (W - L - 10) * v / end; Y = lambda v: H - 30 - (H - 44) * v / high
    out = [f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="Gas over time, at most {p.max():.0f} ppm" font-family="B612, sans-serif" font-size="13" fill="#546E7A">']
    for v in np.arange(0, high + 1, step): out.append(f'<path d="M{L} {Y(v):.1f} H{W - 10}" stroke="#CFD8DC"/><text x="{L - 8}" y="{Y(v) + 4:.1f}" text-anchor="end">{v:.0f}</text>')
    gap = next((g for g in (.5, 1, 2, 5, 10, 20, 30, 60, 120) if end / g <= 8), 240)
    for v in np.arange(0, end + 1e-6, gap): out.append(f'<text x="{X(v):.0f}" y="{H - 10}" text-anchor="middle">{v:g}{" min" if v == 0 else ""}</text>')
    out.append(f'<polyline fill="none" stroke="#C75300" stroke-width="2" stroke-linejoin="round" points="' + ' '.join(f'{X(a):.1f},{Y(b):.1f}' for a, b in zip(t, p)) + '"/>')
    near = lambda part: float(np.min(abs(p[part] - alarm * 1.06))) if len(p[part]) else 0.; late = near(t > end * .75) > near(t < end * .25)          # its words where the line is not
    if alarm < high: out.append(f'<path d="M{L} {Y(alarm):.1f} H{W - 10}" stroke="#B3261E" stroke-dasharray="6 5"/><text x="{W - 12 if late else L + 6}" y="{Y(alarm) - 6:.1f}" text-anchor="{"end" if late else "start"}" fill="#B3261E" stroke="#fff" stroke-width="4" paint-order="stroke">Alarm at {alarm:.0f} ppm</text>')
    return ''.join(out) + '</svg><figcaption>Estimated ppm of methane, minutes since the sensor was first heard.</figcaption>'


def save(page, phone=None, folder=None):
    """writes it where the person finds it. Returns (where in words, what opens it: a path, or an address on a phone)"""
    name = time.strftime('Tarsus report %Y-%m-%d %H.%M.%S.html')
    if phone: return 'Downloads, in Tarsus', phone.to_downloads(name, 'text/html', page.encode())
    folder = pathlib.Path(folder or pathlib.Path.home() / 'Documents' / 'Tarsus'); folder.mkdir(parents=True, exist_ok=True); f = folder / name; f.write_text(page, encoding='utf-8'); return str(f), str(f)
