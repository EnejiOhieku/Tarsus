# Tarsus spider v1: mechanical design

**Why:** the current body cannot hold the real electronics (86 × 68 mm board, 2S LiPo) and its look is not liked,
apart from its style and size. Rebuild from scratch, printable, parametric.

## Fixed by the owner
- 18 × MG90S; 2S LiPo about 2200–3000 mAh; enclose `tarsus_main_board.step`
- Two threaded antenna bulkheads (IPEX leads); OV2640 120° and MaixSense A010 at the front; FSR 400 (Ø7.62 mm) feet
- SolidCraft **0.25.1** locally and in the cloud; native `.sc` files are the source of truth

## Approach (approved)
Two layers: battery and hip servos below, board above. Rejected: one layer (much wider body);
battery slung underneath (loses ground clearance).

## Design
- **Legs:** 30 / 55 / 80 mm. Every joint has a horn on one side and an M3 idler on the other.
- **Battery bay:** 106 × 36 × 19 mm, loaded from the rear (2200 mAh 104 × 35 × 18, or 3000 mAh 5C 73.5 × 34 × 18.2).
- **Hips:** axes about 5 mm further out than in the earlier prototype design; corner servos turned fore-aft to clear the battery.
- **Head:** A010 upright, ears up, cable out of the bottom; OV2640 centred above it on a separate, replaceable plate.
- **Rear:** two 6.5 mm antenna holes with flats, USB-C access, power switch (charging needs the robot off).
- **Feet:** slim TPU cap over the FSR 400, tail in a channel up the shin.
- **Body:** about 50 mm tall, removable shaped lid, smooth edges.

## Changed while building
- **Head:** the hip brackets sweep the full height of the lower layer, so a nose between the front legs limits their inward
  swing to about 15°. The head stands upright on the upper deck instead (agreed), top 30 mm above the lid.
- **Antennas:** upright on the lid's rear corners; the tail is taken by the battery plug, switch and USB plug.
- **Hips:** corners moved to (±32, ±53) mm, middles to ±55.5 mm. Body height is 54.2 mm.
- **Lid:** held by 8 magnets (5 × 2 mm) instead of four M3 screws, at the owner's request. The antenna holes stay; small internal
  antennas on the body's front wall are an option.
- **Servos:** the six femur-lift servos are MG92B at the owner's request; the other twelve stay MG90S.

## Not confirmed
- MG92B height, tab position and hole spacing (see `cad/README.md`)
- Rocker switch: KCD11-size cut-out assumed
- OV2640 module size (8.5 mm square assumed) and cable length
- A010 hole pitch 17.4 ± 0.5 mm and diameter (2.0 or 2.9 mm), scaled from photos → slotted holes; measure before printing
- FSR 400 tail width: slot takes up to 8 mm
- Printed strength: needs stress analysis or a load test

## Out of scope
Firmware, PCB and URDF changes. The URDF hip positions did not match this design and needed updating later.
