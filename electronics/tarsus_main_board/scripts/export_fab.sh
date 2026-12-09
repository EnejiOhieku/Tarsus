#!/usr/bin/env bash
# Tarsus main board fabrication export (JLCPCB): DRC/ERC reports, Gerbers,
# drill, zip, JLCPCB BOM + CPL, STEP, schematic PDF and renders.
#   bash scripts/export_fab.sh
set -euo pipefail
cd "$(dirname "$0")/.."
BOARD=tarsus_main_board.kicad_pcb
SCH=tarsus_main_board.kicad_sch
OUT=fabrication
PY=${KICAD_PY:-$HOME/.local/share/kicad-appimage/bin/python3.11}
mkdir -p "$OUT/gerbers" "$OUT/jlcpcb" reports

echo "== DRC / ERC"
kicad-cli pcb drc --schematic-parity --severity-all --exit-code-violations \
  -o reports/tarsus_main_board-drc.rpt "$BOARD"
kicad-cli sch erc --severity-all -o reports/tarsus_main_board-erc.rpt "$SCH" || true

echo "== gerbers (4 layers, Protel extensions)"
rm -f "$OUT"/gerbers/*
kicad-cli pcb export gerbers \
  --layers F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts \
  --no-x2 --subtract-soldermask \
  -o "$OUT/gerbers/" "$BOARD"

echo "== drill (separate PTH / NPTH)"
kicad-cli pcb export drill --format excellon --drill-origin absolute \
  --excellon-zeros-format decimal --excellon-units mm --excellon-separate-th \
  -o "$OUT/gerbers/" "$BOARD"

echo "== zip"
rm -f "$OUT/tarsus_main_board-gerbers.zip"
(cd "$OUT/gerbers" && zip -q -r ../tarsus_main_board-gerbers.zip .)

echo "== JLCPCB BOM + CPL"
"$PY" scripts/fab_jlcpcb.py 2>&1 | grep -v -E "leak|assert|Debug" || true
cp "$OUT"/jlcpcb/tarsus_main_board-bom-jlcpcb.csv "$OUT"/jlcpcb/tarsus_main_board-cpl-jlcpcb.csv "$OUT"/

echo "== generic POS / BOM / stats"
kicad-cli pcb export pos --format csv --units mm --use-drill-file-origin -o "$OUT/tarsus_main_board-pos.csv" "$BOARD"
kicad-cli sch export bom -o "$OUT/tarsus_main_board-bom.csv" "$SCH"
kicad-cli pcb export stats -o "$OUT/tarsus_main_board-stats.txt" "$BOARD"
cp "$OUT/tarsus_main_board-stats.txt" reports/

echo "== STEP"
kicad-cli pcb export step --subst-models --force -o "$OUT/tarsus_main_board.step" "$BOARD" >/dev/null

echo "== schematic PDF"
kicad-cli sch export pdf -o "$OUT/tarsus_main_board_Schematic.pdf" "$SCH"

echo "== renders"
kicad-cli pcb render --side top --quality basic --width 1600 --height 1265 \
  -o "$OUT/tarsus_main_board_Top.png" "$BOARD"
kicad-cli pcb render --side bottom --quality basic --width 1600 --height 1265 \
  -o "$OUT/tarsus_main_board_Bottom.png" "$BOARD"
kicad-cli pcb render --perspective --rotate -35,0,35 --quality basic \
  --width 2000 --height 1500 -o "$OUT/tarsus_main_board_3D.png" "$BOARD"

echo "== done"
ls -la "$OUT/gerbers"
