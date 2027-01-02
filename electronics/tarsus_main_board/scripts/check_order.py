"""Is the order ready? Compares the parts list and placement with the board, with JLCPCB's own footprints, and with its stock today.

    "$KICAD_PY" scripts/check_order.py             KiCad's Python, internet needed. --boards 5 if more than 2 are assembled

JLCPCB places its footprint (the one EasyEDA shows) at the position and rotation in the placement file. This does the same, and
looks whether every pad lands on the pad with the same number on our board. It orders nothing.
"""
import argparse, csv, json, math, os, re, sys, tempfile, time, urllib.request
import pcbnew

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); FAB = os.path.join(ROOT, 'fabrication'); mm = pcbnew.ToMM
NEAR = .45                          # mm between the middles of two pads that belong together. Pads of different drawings differ in length
EVEN = {                            # the same after half a turn, so their numbering does not matter
    'C492420': 'pin header', 'C492403': 'pin header', 'C2937625': 'pin header', 'C2838328': 'inductor', 'C357209': 'inductor', 'C7427101': 'inductor', 'C318884': 'button, both pins of a side are one contact',
}
OTHER = {                           # their pad -> ours, where the numbering differs
    'C2286': {'1': '2', '2': '1'}, 'C2290': {'1': '2', '2': '1'},      # LEDs: the anode is 1 there and 2 here
}


def get(url, file):
    if not os.path.exists(file):
        with urllib.request.urlopen(urllib.request.Request(url, headers={'User-Agent': 'Mozilla/5.0'}), timeout=40) as r, open(file, 'wb') as f: f.write(r.read())
        time.sleep(.5)
    with open(file, encoding='utf-8', errors='ignore') as f: return f.read()


def theirs(code, folder):
    """[(pad, x, y)] in mm from the middle of JLCPCB's footprint, y up. None if it has none"""
    j = json.loads(get(f'https://easyeda.com/api/products/{code}/components?version=6.4.19.5', f'{folder}/{code}.json'))
    if not j.get('success'): return None
    d = j['result']['packageDetail']['dataStr']; x0, y0 = float(d['head']['x']), float(d['head']['y']); pads = [s.split('~') for s in d['shape'] if s.startswith('PAD~')]
    return [(f[8], (float(f[2]) - x0) * .254, (y0 - float(f[3])) * .254) for f in pads]


def stock(code, folder):
    """(pieces at JLCPCB now, price of one, Basic or Extended)"""
    s = get(f'https://jlcpcb.com/partdetail/{code}', f'{folder}/{code}.html').replace('\\"', '"'); n = re.search(r'"overseasStockCount":(\d+)', s); p = re.search(r'"lowPrice":"?([\d.]+)', s), re.search(r'"highPrice":"?([\d.]+)', s)
    t = re.sub(r'\s+', ' ', re.sub(r'<[^>]+>', ' ', re.sub(r'<(script|style).*?</\1>', '', s, flags=re.S))); k = re.search(r'\b(Basic|Extended|Preferred)\b', t[t.find('Parts Library All Components'):]); return int(n.group(1)) if n else None, max([float(x.group(1)) for x in p if x] or [0.]), k.group(1) if k else '?'


def main():
    a = argparse.ArgumentParser(); a.add_argument('--boards', type=int, default=2, help='how many are assembled'); a.add_argument('--folder', help='keeps the downloads here. Delete it for fresh stock numbers'); a = a.parse_args(); folder = a.folder or tempfile.mkdtemp(); os.makedirs(folder, exist_ok=True)
    b = pcbnew.LoadBoard(os.path.join(ROOT, 'tarsus_main_board.kicad_pcb')); o = b.GetDesignSettings().GetAuxOrigin(); wrong, notes, cost, extended = [], [], 0., 0
    with open(os.path.join(FAB, 'tarsus_main_board-bom-jlcpcb.csv')) as f: bom = list(csv.DictReader(f))
    with open(os.path.join(FAB, 'tarsus_main_board-cpl-jlcpcb.csv')) as f: cpl = {r['Designator']: r for r in csv.DictReader(f)}
    code = {d: r['LCSC'] for r in bom for d in r['Designator'].split(',')}; board = {f.GetReference(): f for f in b.GetFootprints()}
    for d in sorted(set(code) ^ set(cpl)): wrong.append(f'{d} is in only one of the two files')
    for d, f in board.items():
        want = f.GetFieldText('LCSC').strip() if f.HasField('LCSC') else ''
        if want != code.get(d, '') and not f.IsDNP() and not f.IsExcludedFromBOM(): wrong.append(f'{d} is {want or "without a part number"} on the board and {code.get(d, "missing")} in the parts list')
    for r in bom:
        c, refs = r['LCSC'], r['Designator'].split(','); n, price, kind = stock(c, folder); need = len(refs) * a.boards; cost += need * price; extended += kind == 'Extended'
        if n is None: notes.append(f'{c} ({r["Comment"]}): no stock number found, look it up')
        elif n < need: wrong.append(f'{c} ({r["Comment"]}): {n} in stock, {need} needed')
        elif n < 20 * need: notes.append(f'{c} ({r["Comment"]}): only {n} left, {need} needed')
        pads = theirs(c, folder)
        if pads is None: notes.append(f'{c} ({", ".join(refs)}): JLCPCB has no footprint to compare. Look at it in the preview'); continue
        for d in refs:
            if d not in cpl or d not in board: continue
            x, y, t = float(cpl[d]['Mid X']), float(cpl[d]['Mid Y']), math.radians(float(cpl[d]['Rotation'])); ours = {}
            for p in board[d].Pads(): ours.setdefault(p.GetNumber(), []).append((mm(p.GetPosition().x - o.x), -mm(p.GetPosition().y - o.y)))
            if 'ESP32' in board[d].GetFPIDAsString(): pads = [p for p in pads if p[0] != '41']           # the pad below is drawn as one there and as many here
            far, met = 0., 0
            for name, px, py in pads:
                q = OTHER.get(c, {}).get(name, name); to = [u for v in ours.values() for u in v] if c in EVEN else ours.get(q)
                if to: met += 1; X, Y = x + math.cos(t) * px - math.sin(t) * py, y + math.sin(t) * px + math.cos(t) * py; far = max(far, min(math.hypot(X - u, Y - v) for u, v in to))
            if far > NEAR or met < 2: wrong.append(f'{d} ({c}): a pad lands {far:.1f} mm beside ours. Turned or shifted wrongly?')
    print(f'{len(cpl)} parts on {len(bom)} lines, {extended} of them Extended. The parts for {a.boards} boards cost about {cost:.0f} US dollars at single prices, without assembly, boards, shipping and tax.')
    for n in notes: print('Look at:', n)
    for w in wrong: print('WRONG:', w)
    print('Not ready' if wrong else 'Parts, placement and stock are all right. Still look at the preview before you pay.'); return bool(wrong)


if __name__ == '__main__': sys.exit(main())
