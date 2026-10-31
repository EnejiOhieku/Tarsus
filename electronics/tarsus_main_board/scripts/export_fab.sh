#!/usr/bin/env bash
# Tarsus fabrication export: Gerbers, drill, CPL, BOM, STEP, renders.
set -euo pipefail
cd "$(dirname "$0")/.."
BOARD=tarsus_main_board.kicad_pcb
SCH=tarsus_main_board.kicad_sch
OUT=fabrication
mkdir -p "$OUT/gerbers" "$OUT/assembly" reports/renders

echo "== gerbers"
kicad-cli pcb export gerbers \
  --layers F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts \
  --no-x2 --subtract-soldermask \
  -o "$OUT/gerbers/" "$BOARD"

echo "== drill"
kicad-cli pcb export drill --format excellon --drill-origin absolute \
  --excellon-zeros-format decimal --excellon-units mm \
  -o "$OUT/gerbers/" "$BOARD"

echo "== position (CPL)"
kicad-cli pcb export pos --format csv --units mm --use-drill-file-origin \
  -o "$OUT/assembly/tarsus_cpl.csv" "$BOARD"

echo "== BOM"
python3 "$HOME/.config/opencode/skills/bom/scripts/bom_manager.py" export \
  "$SCH" -o "$OUT/assembly/tarsus_bom.csv" || true

echo "== STEP"
kicad-cli pcb export step --subst-models --force \
  -o "$OUT/tarsus_main_board.step" "$BOARD"

echo "== renders"
kicad-cli pcb render --side top --quality high --width 2400 --height 1800 \
  -o reports/renders/top.png "$BOARD"
kicad-cli pcb render --side bottom --quality high --width 2400 --height 1800 \
  -o reports/renders/bottom.png "$BOARD"
kicad-cli pcb render --perspective --rotate -35,0,35 --quality high \
  --width 2400 --height 1800 -o reports/renders/iso.png "$BOARD"

echo "== done"
ls -la "$OUT/gerbers" "$OUT/assembly"