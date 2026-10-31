import uuid
from pathlib import Path

def new_uuid():
    return str(uuid.uuid4())

sch_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch')
with open(sch_path, 'r', encoding='utf-8') as f:
    content = f.read()

# 1. Update Section Titles
content = content.replace(
    'SECTION 3: DUAL 5V/5A SERVO BUCK REGULATORS (10A TOTAL)',
    'SECTION 3: 10A SYNCHRONOUS BUCK REGULATOR (5.5V V_SERVO)'
)
content = content.replace(
    'SECTION 4: 3.3V SYSTEM LOGIC LDO',
    'SECTION 4: 3A SYNCHRONOUS BUCK REGULATOR (3.3V SYSTEM LOGIC)'
)

# 2. Update USB labels on Main ESP32-S3 (U1)
content = content.replace(
    '(global_label "USB_D-"\n\t\t(shape bidirectional)\n\t\t(at 119.38 285.75 0)',
    '(global_label "MAIN_USB_D-"\n\t\t(shape bidirectional)\n\t\t(at 119.38 285.75 0)'
)
content = content.replace(
    '(global_label "USB_D+"\n\t\t(shape bidirectional)\n\t\t(at 119.38 288.29 0)',
    '(global_label "MAIN_USB_D+"\n\t\t(shape bidirectional)\n\t\t(at 119.38 288.29 0)'
)

def make_wire(x1, y1, x2, y2):
    return f"""\t(wire
\t\t(pts
\t\t\t(xy {x1:.4f} {y1:.4f}) (xy {x2:.4f} {y2:.4f})
\t\t)
\t\t(stroke
\t\t\t(width 0)
\t\t\t(type default)
\t\t)
\t\t(uuid "{new_uuid()}")
\t)
"""

def make_global_label(name, shape, x, y, rot=0):
    justify = "left" if rot == 0 else ("right" if rot == 180 else "center")
    return f"""\t(global_label "{name}"
\t\t(shape {shape})
\t\t(at {x:.4f} {y:.4f} {rot})
\t\t(fields_autoplaced yes)
\t\t(effects
\t\t\t(font
\t\t\t\t(size 1.27 1.27)
\t\t\t)
\t\t\t(justify {justify})
\t\t)
\t\t(uuid "{new_uuid()}")
\t\t(property "Intersheetrefs" "${{INTERSHEET_REFS}}"
\t\t\t(at {x:.4f} {y:.4f} {rot})
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t\t(hide yes)
\t\t\t)
\t\t)
\t)
"""

def make_no_connect(x, y):
    return f"""\t(no_connect
\t\t(at {x:.4f} {y:.4f})
\t\t(uuid "{new_uuid()}")
\t)
"""

elements = []

# ==========================================
# SECTION 3: 10A BUCK WIRING
# ==========================================
# VIN: U_BUCK_10A (325.12, 52.07), C_IN1 (314.96, 48.26), C_IN2 (307.34, 48.26)
elements.append(make_wire(325.12, 52.07, 325.12, 48.26))
elements.append(make_wire(325.12, 48.26, 314.96, 48.26))
elements.append(make_wire(314.96, 48.26, 307.34, 48.26))
elements.append(make_wire(307.34, 48.26, 304.80, 48.26))
elements.append(make_global_label("VBAT_SW", "bidirectional", 304.80, 48.26, rot=180))

# C_IN GND: (307.34, 55.88) and (314.96, 55.88)
elements.append(make_wire(307.34, 55.88, 314.96, 55.88))
elements.append(make_wire(314.96, 55.88, 314.96, 58.42))
elements.append(make_global_label("GND", "bidirectional", 314.96, 58.42, rot=270))

# EN (325.12, 57.15) to VIN
elements.append(make_wire(325.12, 57.15, 320.04, 57.15))
elements.append(make_wire(320.04, 57.15, 320.04, 48.26))
elements.append(make_wire(320.04, 48.26, 325.12, 48.26))

# MODE (325.12, 62.23) to GND
elements.append(make_wire(325.12, 62.23, 317.50, 62.23))
elements.append(make_global_label("GND", "bidirectional", 317.50, 62.23, rot=180))

# VREG5 (325.12, 64.77) to C_VREG5 pin 1 (312.42, 64.77)
elements.append(make_wire(325.12, 64.77, 312.42, 64.77))
elements.append(make_wire(312.42, 72.39, 312.42, 74.93))
elements.append(make_global_label("GND", "bidirectional", 312.42, 74.93, rot=270))

# SS (325.12, 67.31) to C_SS pin 1 (320.04, 67.31)
elements.append(make_wire(325.12, 67.31, 320.04, 67.31))
elements.append(make_wire(320.04, 74.93, 320.04, 77.47))
elements.append(make_global_label("GND", "bidirectional", 320.04, 77.47, rot=270))

# AGND (332.74, 77.47) and PGND (337.82, 77.47)
elements.append(make_wire(332.74, 77.47, 337.82, 77.47))
elements.append(make_wire(337.82, 77.47, 337.82, 82.55))
elements.append(make_global_label("GND", "bidirectional", 337.82, 82.55, rot=270))

# SW (345.44, 52.07) to L_SERVO_10A pin 1 (355.60, 52.07)
elements.append(make_wire(345.44, 52.07, 355.60, 52.07))
elements.append(make_wire(363.22, 52.07, 375.92, 52.07))
elements.append(make_global_label("V_SERVO", "bidirectional", 375.92, 52.07, rot=0))

# BOOT (345.44, 57.15) with C_BOOT pin 1 (346.71, 57.15) to pin 2 (354.33, 57.15) to SW (354.33, 52.07)
elements.append(make_wire(345.44, 57.15, 346.71, 57.15))
elements.append(make_wire(354.33, 57.15, 354.33, 52.07))

# PGOOD (345.44, 67.31) -> No Connect
elements.append(make_no_connect(345.44, 67.31))

# FB (345.44, 62.23) to divider
elements.append(make_wire(364.49, 52.07, 364.49, 60.96)) # V_SERVO to R_FB1 pin 1
elements.append(make_wire(345.44, 62.23, 358.14, 62.23))
elements.append(make_wire(358.14, 62.23, 358.14, 70.485))
elements.append(make_wire(358.14, 70.485, 364.49, 70.485))
elements.append(make_wire(364.49, 68.58, 364.49, 72.39)) # R_FB1 pin 2 to R_FB2 pin 1
elements.append(make_wire(364.49, 80.01, 364.49, 82.55))
elements.append(make_global_label("GND", "bidirectional", 364.49, 82.55, rot=270))

# Output Caps (374.65, 382.27, 389.89)
for xpos in [374.65, 382.27, 389.89]:
    elements.append(make_wire(xpos, 52.07, xpos, 60.96))
elements.append(make_wire(374.65, 52.07, 396.24, 52.07)) # V_SERVO top rail
elements.append(make_wire(374.65, 68.58, 389.89, 68.58)) # GND bottom rail
elements.append(make_wire(374.65, 68.58, 374.65, 71.12))
elements.append(make_global_label("GND", "bidirectional", 374.65, 71.12, rot=270))

# LED indicator
elements.append(make_wire(396.24, 52.07, 396.24, 57.15))
elements.append(make_wire(396.24, 64.77, 400.05, 64.77))
elements.append(make_wire(400.05, 64.77, 400.05, 71.12)) # to Anode pin 2
elements.append(make_wire(392.43, 71.12, 389.89, 71.12)) # Cathode to GND
elements.append(make_wire(389.89, 71.12, 389.89, 68.58))


# ==========================================
# SECTION 4: 3A 3.3V BUCK WIRING
# ==========================================
# VIN (445.77, 34.29) and C_IN (438.15, 30.48)
elements.append(make_wire(445.77, 34.29, 445.77, 30.48))
elements.append(make_wire(445.77, 30.48, 438.15, 30.48))
elements.append(make_wire(438.15, 30.48, 433.07, 30.48))
elements.append(make_global_label("VBAT_SW", "bidirectional", 433.07, 30.48, rot=180))
elements.append(make_wire(438.15, 38.10, 438.15, 40.64))
elements.append(make_global_label("GND", "bidirectional", 438.15, 40.64, rot=270))

# EN (445.77, 39.37) to VIN
elements.append(make_wire(445.77, 39.37, 441.96, 39.37))
elements.append(make_wire(441.96, 39.37, 441.96, 30.48))

# GND (455.93, 44.45)
elements.append(make_wire(455.93, 44.45, 455.93, 46.99))
elements.append(make_global_label("GND", "bidirectional", 455.93, 46.99, rot=270))

# SW (466.09, 34.29) to L_3V3 pin 1 (473.71, 34.29)
elements.append(make_wire(466.09, 34.29, 473.71, 34.29))
elements.append(make_wire(466.09, 36.83, 466.09, 41.91)) # VBST to C_BST pin 1
elements.append(make_wire(473.71, 41.91, 473.71, 34.29)) # C_BST pin 2 to SW
elements.append(make_wire(481.33, 34.29, 514.35, 34.29)) # +3V3 bus
elements.append(make_global_label("+3V3", "bidirectional", 488.95, 34.29, rot=0))

# VFB divider
elements.append(make_wire(486.41, 34.29, 486.41, 41.91)) # +3V3 to R_FB1 pin 1
elements.append(make_wire(466.09, 39.37, 478.79, 39.37))
elements.append(make_wire(478.79, 39.37, 478.79, 51.435))
elements.append(make_wire(478.79, 51.435, 486.41, 51.435))
elements.append(make_wire(486.41, 49.53, 486.41, 53.34))
elements.append(make_wire(486.41, 60.96, 486.41, 63.50))
elements.append(make_global_label("GND", "bidirectional", 486.41, 63.50, rot=270))

# Output Caps (495.30, 502.92)
for xpos in [495.30, 502.92]:
    elements.append(make_wire(xpos, 34.29, xpos, 41.91))
elements.append(make_wire(495.30, 49.53, 502.92, 49.53))
elements.append(make_wire(495.30, 49.53, 495.30, 52.07))
elements.append(make_global_label("GND", "bidirectional", 495.30, 52.07, rot=270))

# LED indicator
elements.append(make_wire(509.27, 34.29, 509.27, 38.10))
elements.append(make_wire(509.27, 45.72, 486.41, 45.72))
elements.append(make_wire(486.41, 38.10, 486.41, 36.00))
elements.append(make_global_label("GND", "bidirectional", 486.41, 36.00, rot=90))

# Vision LC Filter FB_VIS (514.35, 34.29) to (521.97, 34.29)
elements.append(make_wire(521.97, 34.29, 528.32, 34.29))
elements.append(make_global_label("+3V3_VIS", "bidirectional", 528.32, 34.29, rot=0))


# ==========================================
# USB MULTIPLEXER & MODE SWITCH
# ==========================================
# U_USB_SW VCC (55.88, 44.45) & C_USB_SW (64.77, 40.64)
elements.append(make_wire(55.88, 44.45, 55.88, 39.37))
elements.append(make_global_label("+3V3", "bidirectional", 55.88, 39.37, rot=90))
elements.append(make_wire(55.88, 40.64, 64.77, 40.64))
elements.append(make_wire(64.77, 48.26, 64.77, 50.80))
elements.append(make_global_label("GND", "bidirectional", 64.77, 50.80, rot=270))

# GND (55.88, 64.77)
elements.append(make_wire(55.88, 64.77, 55.88, 67.31))
elements.append(make_global_label("GND", "bidirectional", 55.88, 67.31, rot=270))

# D+, D- on U_USB_SW (45.72, 49.53 and 45.72, 52.07)
elements.append(make_wire(45.72, 49.53, 43.18, 49.53))
elements.append(make_global_label("USB_D+", "bidirectional", 43.18, 49.53, rot=180))
elements.append(make_wire(45.72, 52.07, 43.18, 52.07))
elements.append(make_global_label("USB_D-", "bidirectional", 43.18, 52.07, rot=180))

# HSD1+, HSD1- to MAIN ESP32
elements.append(make_wire(66.04, 57.15, 68.58, 57.15))
elements.append(make_global_label("MAIN_USB_D+", "bidirectional", 68.58, 57.15, rot=0))
elements.append(make_wire(66.04, 59.69, 68.58, 59.69))
elements.append(make_global_label("MAIN_USB_D-", "bidirectional", 68.58, 59.69, rot=0))

# HSD2+, HSD2- to VISION ESP32
elements.append(make_wire(66.04, 49.53, 68.58, 49.53))
elements.append(make_global_label("VIS_USB_D+", "bidirectional", 68.58, 49.53, rot=0))
elements.append(make_wire(66.04, 52.07, 68.58, 52.07))
elements.append(make_global_label("VIS_USB_D-", "bidirectional", 68.58, 52.07, rot=0))

# ~OE (45.72, 57.15) to R_OE_PD (35.56, 55.88)
elements.append(make_wire(45.72, 57.15, 35.56, 57.15))
elements.append(make_wire(35.56, 57.15, 35.56, 55.88))
elements.append(make_wire(35.56, 63.50, 35.56, 66.04))
elements.append(make_global_label("GND", "bidirectional", 35.56, 66.04, rot=270))
elements.append(make_global_label("USB_SW_OE", "bidirectional", 40.64, 57.15, rot=180))

# SEL (45.72, 59.69) to R_SEL_PD (41.91, 60.96)
elements.append(make_wire(45.72, 59.69, 41.91, 59.69))
elements.append(make_wire(41.91, 59.69, 41.91, 60.96))
elements.append(make_wire(41.91, 68.58, 41.91, 71.12))
elements.append(make_global_label("GND", "bidirectional", 41.91, 71.12, rot=270))
elements.append(make_global_label("USB_SW_SEL", "bidirectional", 41.91, 59.69, rot=180))

# SW_USB_MODE
# Pin 3 (Common at 50.80, 69.85) to +3V3
elements.append(make_wire(50.80, 69.85, 45.72, 69.85))
elements.append(make_global_label("+3V3", "bidirectional", 45.72, 69.85, rot=180))
# Pin 1 (MAIN at 60.96, 67.31) to USB_SW_SEL
elements.append(make_wire(60.96, 67.31, 66.04, 67.31))
elements.append(make_global_label("USB_SW_SEL", "bidirectional", 66.04, 67.31, rot=0))
# Pin 2 (CHG ONLY at 60.96, 69.85) to USB_SW_OE
elements.append(make_wire(60.96, 69.85, 66.04, 69.85))
elements.append(make_global_label("USB_SW_OE", "bidirectional", 66.04, 69.85, rot=0))
# Pin 4 (VISION at 60.96, 72.39) -> No connect
elements.append(make_no_connect(60.96, 72.39))

# J1 USB D+, D-
elements.append(make_wire(48.26, 52.07, 50.80, 52.07))
elements.append(make_global_label("USB_D-", "bidirectional", 50.80, 52.07, rot=0))
elements.append(make_wire(48.26, 57.15, 48.26, 59.69))
elements.append(make_wire(48.26, 59.69, 50.80, 59.69))
elements.append(make_global_label("USB_D+", "bidirectional", 50.80, 59.69, rot=0))

# Power flags
elements.append(make_global_label("GND", "bidirectional", 25.40, 20.32, rot=0))
elements.append(make_global_label("VBUS", "bidirectional", 35.56, 20.32, rot=0))
elements.append(make_global_label("+3V3", "bidirectional", 44.45, 20.32, rot=0))
elements.append(make_global_label("V_SERVO", "bidirectional", 54.61, 20.32, rot=0))
elements.append(make_global_label("VBAT_SW", "bidirectional", 64.77, 20.32, rot=0))

# Insert before sheet_instances
insert_marker = "(sheet_instances"
insert_at = content.rfind(insert_marker)
if insert_at == -1:
    raise ValueError("Could not find (sheet_instances insertion point")

injection = "".join(elements)
new_content = content[:insert_at] + injection + content[insert_at:]

with open(sch_path, 'w', encoding='utf-8') as f:
    f.write(new_content)

print(f"Successfully added {len(elements)} wires, labels, and no-connects!")
