import re
import uuid
import math
import shutil
import subprocess
from pathlib import Path

sch_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch')
cleaned_path = Path('/tmp/tarsus_cleaned.kicad_sch')

with open(cleaned_path, 'r', encoding='utf-8') as f:
    text = f.read()

# 1. Update Section Titles
text = text.replace(
    'SECTION 3: DUAL 5V/5A SERVO BUCK REGULATORS (10A TOTAL)',
    'SECTION 3: 10A SYNCHRONOUS BUCK REGULATOR (5.5V V_SERVO)'
)
text = text.replace(
    'SECTION 4: 3.3V SYSTEM LOGIC LDO',
    'SECTION 4: 3A SYNCHRONOUS BUCK REGULATOR (3.3V SYSTEM LOGIC)'
)

# 2. Update USB labels on Main ESP32-S3 (U1)
text = text.replace(
    '(global_label "USB_D-"\n\t\t(shape bidirectional)\n\t\t(at 119.38 285.75 0)',
    '(global_label "MAIN_USB_D-"\n\t\t(shape bidirectional)\n\t\t(at 119.38 285.75 0)'
)
text = text.replace(
    '(global_label "USB_D+"\n\t\t(shape bidirectional)\n\t\t(at 119.38 288.29 0)',
    '(global_label "MAIN_USB_D+"\n\t\t(shape bidirectional)\n\t\t(at 119.38 288.29 0)'
)

# 3. Clean up dangling wires from deleted J2, J3, AUX ports, and old buck converters
def should_remove_wire(x1, y1, x2, y2):
    # Old buck region: 280 <= x <= 420, 110 <= y <= 170
    if (280 <= x1 <= 420 and 110 <= y1 <= 170) or (280 <= x2 <= 420 and 110 <= y2 <= 170):
        return True
    # Old J2/J3 region: 50 <= x <= 165, 480 <= y <= 565
    if (50 <= x1 <= 165 and 480 <= y1 <= 565) or (50 <= x2 <= 165 and 480 <= y2 <= 565):
        return True
    # Old AUX PWM wire stubs: 440 <= x <= 570, 290 <= y <= 380
    if (440 <= x1 <= 570 and 290 <= y1 <= 380) or (440 <= x2 <= 570 and 290 <= y2 <= 380):
        return True
    # PCA9685 PWM outputs 9-11 dangling stubs
    if (295 <= x1 <= 305 and 260 <= y1 <= 270) or (295 <= x2 <= 305 and 260 <= y2 <= 270):
        return True
    if (295 <= x1 <= 305 and 350 <= y1 <= 360) or (295 <= x2 <= 305 and 350 <= y2 <= 360):
        return True
    return False

wires_to_remove = []
for m in re.finditer(r'\t\(wire\b.*?\n\t\)', text, re.DOTALL):
    wire_block = m.group(0)
    pts = re.findall(r'\(xy ([^ )]+) ([^ )]+)\)', wire_block)
    if len(pts) == 2:
        x1, y1 = float(pts[0][0]), float(pts[0][1])
        x2, y2 = float(pts[1][0]), float(pts[1][1])
        if should_remove_wire(x1, y1, x2, y2):
            wires_to_remove.append(wire_block)

print(f"Removing {len(wires_to_remove)} old dangling wire segments...")
for w in wires_to_remove:
    text = text.replace(w, '')

# Also remove old global labels in deleted J2/J3 region
labels_to_remove = []
for m in re.finditer(r'\t\(global_label \"([^\"]+)\".*?\n\t\)', text, re.DOTALL):
    lbl_block = m.group(0)
    m_at = re.search(r'\(at ([^ )]+) ([^ )]+)', lbl_block)
    if m_at:
        x, y = float(m_at.group(1)), float(m_at.group(2))
        if y > 490 and x < 180: # in old J2/J3 area
            labels_to_remove.append(lbl_block)

print(f"Removing {len(labels_to_remove)} old labels in deleted J2/J3 region...")
for l in labels_to_remove:
    text = text.replace(l, '')

# Fix U_BUCK_10A footprint in text if present
text = text.replace('Texas_RNN0018A_VQFN-HR-18-1EP_3.5x3.5mm_P0.5mm', 'Texas_RNN0018A')
text = text.replace('SW_Slide_1P3T_CK_OS103011MS8QP1', 'SW_SP3T_PCM13')
text = text.replace('L_Bourns_SRP1265A', 'L_Bourns_SRP1245A')
text = text.replace('L_Bourns_SRP4020TA', 'L_Coilcraft_XAL4020-XXX')

# Helper functions for generating S-expressions
def new_uuid():
    return str(uuid.uuid4())

def make_symbol(lib_id, ref, val, fp, x, y, rot=0, desc=''):
    sym_u = new_uuid()
    p1_u = new_uuid()
    p2_u = new_uuid()
    
    if lib_id == "power:PWR_FLAG":
        pin_block = f"""\t\t(pin "1"
\t\t\t(uuid "{p1_u}")
\t\t)"""
    else:
        pin_block = f"""\t\t(pin "1"
\t\t\t(uuid "{p1_u}")
\t\t)
\t\t(pin "2"
\t\t\t(uuid "{p2_u}")
\t\t)"""

    return f"""\t(symbol
\t\t(lib_id "{lib_id}")
\t\t(at {x:.2f} {y:.2f} {rot})
\t\t(unit 1)
\t\t(body_style 1)
\t\t(exclude_from_sim no)
\t\t(in_bom yes)
\t\t(on_board yes)
\t\t(in_pos_files yes)
\t\t(dnp no)
\t\t(uuid "{sym_u}")
\t\t(property "Reference" "{ref}"
\t\t\t(at {x:.2f} {y-3.81:.2f} 0)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Value" "{val}"
\t\t\t(at {x:.2f} {y+3.81:.2f} 0)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Footprint" "{fp}"
\t\t\t(at {x:.2f} {y:.2f} 0)
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Datasheet" ""
\t\t\t(at {x:.2f} {y:.2f} 0)
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Description" "{desc}"
\t\t\t(at {x:.2f} {y:.2f} 0)
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
{pin_block}
\t\t(instances
\t\t\t(project "tarsus_main_board"
\t\t\t\t(path "/44f02a75-3141-486c-ae96-cf48718534a3"
\t\t\t\t\t(reference "{ref}")
\t\t\t\t\t(unit 1)
\t\t\t\t)
\t\t\t)
\t\t)
\t)\n"""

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
\t)\n"""

def make_global_label(name, shape, x, y, rot=0):
    justify = "left" if rot in (0, 90) else "right"
    return f"""\t(global_label "{name}"
\t\t(shape {shape})
\t\t(at {x:.2f} {y:.2f} {rot})
\t\t(effects
\t\t\t(font
\t\t\t\t(size 1.27 1.27)
\t\t\t)
\t\t\t(justify {justify})
\t\t)
\t\t(uuid "{new_uuid()}")
\t\t(property "Intersheetrefs" "${{INTERSHEET_REFS}}"
\t\t\t(at {x:.2f} {y:.2f} 0)
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t)\n"""

def make_no_connect(x, y):
    return f"""\t(no_connect
\t\t(at {x:.4f} {y:.4f})
\t\t(uuid "{new_uuid()}")
\t)\n"""

symbols_str = ""
wires_str = ""

# ==========================================
# Section 3: 10A Buck Regulator Passives
# ==========================================
# C_IN_10A_1, C_IN_10A_2 at (314.96, 52.07) & (307.34, 52.07)
symbols_str += make_symbol("Device:C", "C_IN_10A_1", "22uF", "Capacitor_SMD:C_1210_3225Metric", 314.96, 52.07)
symbols_str += make_symbol("Device:C", "C_IN_10A_2", "22uF", "Capacitor_SMD:C_1210_3225Metric", 307.34, 52.07)

# C_VREG5_10A at (312.42, 68.58)
symbols_str += make_symbol("Device:C", "C_VREG5_10A", "2.2uF", "Capacitor_SMD:C_0603_1608Metric", 312.42, 68.58)

# C_SS_10A at (320.04, 71.12)
symbols_str += make_symbol("Device:C", "C_SS_10A", "10nF", "Capacitor_SMD:C_0603_1608Metric", 320.04, 71.12)

# L_SERVO_10A rot=90 at (359.41, 52.07)
symbols_str += make_symbol("Device:L", "L_SERVO_10A", "1.0uH_15A", "Inductor_SMD:L_Bourns_SRP1245A", 359.41, 52.07, rot=90)

# C_BOOT_10A rot=90 at (350.52, 57.15)
symbols_str += make_symbol("Device:C", "C_BOOT_10A", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 350.52, 57.15, rot=90)

# R_FB1_10A at (364.49, 64.77)
symbols_str += make_symbol("Device:R", "R_FB1_10A", "56k", "Resistor_SMD:R_0603_1608Metric", 364.49, 64.77)

# R_FB2_10A at (364.49, 76.20)
symbols_str += make_symbol("Device:R", "R_FB2_10A", "6.8k", "Resistor_SMD:R_0603_1608Metric", 364.49, 76.20)

# Output filter caps C_OUT_10A_1..3
symbols_str += make_symbol("Device:C", "C_OUT_10A_1", "47uF", "Capacitor_SMD:C_1210_3225Metric", 374.65, 64.77)
symbols_str += make_symbol("Device:C", "C_OUT_10A_2", "47uF", "Capacitor_SMD:C_1210_3225Metric", 382.27, 64.77)
symbols_str += make_symbol("Device:C", "C_OUT_10A_3", "47uF", "Capacitor_SMD:C_1210_3225Metric", 389.89, 64.77)

# Indicator: R_LED_5V5 at (396.24, 60.96)
symbols_str += make_symbol("Device:R", "R_LED_5V5", "1.5k", "Resistor_SMD:R_0603_1608Metric", 396.24, 60.96)
# LED_5V5 rot=90 at (396.24, 71.12), Pin 2(A): (396.24, 67.31), Pin 1(K): (396.24, 74.93)
symbols_str += make_symbol("Device:LED", "LED_5V5", "Green", "LED_SMD:LED_0603_1608Metric", 396.24, 71.12, rot=90)

# ==========================================
# Section 3: 10A Buck Wiring
# ==========================================
# VIN & EN to VBAT_SW
wires_str += make_wire(325.12, 52.07, 325.12, 48.26)
wires_str += make_wire(325.12, 48.26, 314.96, 48.26)
wires_str += make_wire(314.96, 48.26, 307.34, 48.26)
wires_str += make_wire(307.34, 48.26, 304.80, 48.26)
wires_str += make_global_label("VBAT_SW", "bidirectional", 304.80, 48.26, rot=180)

# EN tied to VIN via 320.04
wires_str += make_wire(325.12, 57.15, 320.04, 57.15)
wires_str += make_wire(320.04, 57.15, 320.04, 48.26)
wires_str += make_wire(320.04, 48.26, 325.12, 48.26)

# Input caps ground
wires_str += make_wire(307.34, 55.88, 314.96, 55.88)
wires_str += make_wire(314.96, 55.88, 314.96, 58.42)
wires_str += make_global_label("GND", "bidirectional", 314.96, 58.42, rot=270)

# MODE to GND (Forced PWM mode)
wires_str += make_wire(325.12, 62.23, 317.50, 62.23)
wires_str += make_global_label("GND", "bidirectional", 317.50, 62.23, rot=180)

# VREG5 bypass cap
wires_str += make_wire(325.12, 64.77, 312.42, 64.77)
wires_str += make_wire(312.42, 72.39, 312.42, 74.93)
wires_str += make_global_label("GND", "bidirectional", 312.42, 74.93, rot=270)

# SS soft-start cap
wires_str += make_wire(325.12, 67.31, 320.04, 67.31)
wires_str += make_wire(320.04, 74.93, 320.04, 77.47)
wires_str += make_global_label("GND", "bidirectional", 320.04, 77.47, rot=270)

# AGND & PGND to GND
wires_str += make_wire(332.74, 77.47, 337.82, 77.47)
wires_str += make_wire(337.82, 77.47, 337.82, 82.55)
wires_str += make_global_label("GND", "bidirectional", 337.82, 82.55, rot=270)

# SW node to Inductor L_SERVO_10A (355.60, 52.07)
wires_str += make_wire(345.44, 52.07, 355.60, 52.07)

# Inductor output (363.22, 52.07) to V_SERVO rail
wires_str += make_wire(363.22, 52.07, 375.92, 52.07)
wires_str += make_global_label("V_SERVO", "bidirectional", 375.92, 52.07, rot=0)

# BOOT node: U_BUCK pin 1 (345.44, 57.15) to C_BOOT Pin 1 (346.71, 57.15)
wires_str += make_wire(345.44, 57.15, 346.71, 57.15)
# C_BOOT Pin 2 (354.33, 57.15) to SW node (354.33, 52.07)
wires_str += make_wire(354.33, 57.15, 354.33, 52.07)

# PGOOD pin 16: no-connect
wires_str += make_no_connect(345.44, 67.31)

# Feedback Divider:
# V_SERVO to R_FB1 Pin 1 (364.49, 60.96)
wires_str += make_wire(364.49, 52.07, 364.49, 60.96)
# FB Pin 13 (345.44, 62.23) to R_FB1/R_FB2 junction (364.49, 70.485)
wires_str += make_wire(345.44, 62.23, 358.14, 62.23)
wires_str += make_wire(358.14, 62.23, 358.14, 70.485)
wires_str += make_wire(358.14, 70.485, 364.49, 70.485)
wires_str += make_wire(364.49, 68.58, 364.49, 72.39)
# R_FB2 Pin 2 (364.49, 80.01) to GND
wires_str += make_wire(364.49, 80.01, 364.49, 82.55)
wires_str += make_global_label("GND", "bidirectional", 364.49, 82.55, rot=270)

# Output Capacitors (374.65, 382.27, 389.89)
for xpos in [374.65, 382.27, 389.89]:
    wires_str += make_wire(xpos, 52.07, xpos, 60.96)
wires_str += make_wire(374.65, 52.07, 396.24, 52.07)
wires_str += make_wire(374.65, 68.58, 389.89, 68.58)
wires_str += make_wire(374.65, 68.58, 374.65, 71.12)
wires_str += make_global_label("GND", "bidirectional", 374.65, 71.12, rot=270)

# Output LED Indicator
wires_str += make_wire(396.24, 52.07, 396.24, 57.15)
wires_str += make_wire(396.24, 64.77, 396.24, 67.31)
wires_str += make_wire(396.24, 74.93, 396.24, 77.47)
wires_str += make_global_label("GND", "bidirectional", 396.24, 77.47, rot=270)

# ==========================================
# Section 4: 3A 3.3V Buck Regulator Passives
# ==========================================
symbols_str += make_symbol("Device:C", "C_IN_3V3", "10uF", "Capacitor_SMD:C_0805_2012Metric", 438.15, 34.29)
symbols_str += make_symbol("Device:L", "L_3V3", "2.2uH_4A", "Inductor_SMD:L_Coilcraft_XAL4020-XXX", 477.52, 34.29, rot=90)
symbols_str += make_symbol("Device:C", "C_BST_3V3", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 469.90, 41.91, rot=90)
symbols_str += make_symbol("Device:R", "R_FB1_3V3", "33k", "Resistor_SMD:R_0603_1608Metric", 486.41, 45.72)
symbols_str += make_symbol("Device:R", "R_FB2_3V3", "10k", "Resistor_SMD:R_0603_1608Metric", 486.41, 57.15)
symbols_str += make_symbol("Device:C", "C_OUT_3V3_1", "22uF", "Capacitor_SMD:C_0805_2012Metric", 495.30, 45.72)
symbols_str += make_symbol("Device:C", "C_OUT_3V3_2", "22uF", "Capacitor_SMD:C_0805_2012Metric", 502.92, 45.72)
symbols_str += make_symbol("Device:R", "R_LED_3V3", "1k", "Resistor_SMD:R_0603_1608Metric", 509.27, 41.91)
symbols_str += make_symbol("Device:LED", "LED_3V3", "Blue", "LED_SMD:LED_0603_1608Metric", 509.27, 52.07, rot=90)
symbols_str += make_symbol("Device:L", "FB_VIS", "FB_600R_2A", "Inductor_SMD:L_0805_2012Metric", 518.16, 34.29, rot=90)

# ==========================================
# Section 4: 3.3V Buck Wiring
# ==========================================
# VIN to VBAT_SW
wires_str += make_wire(445.77, 34.29, 445.77, 30.48)
wires_str += make_wire(445.77, 30.48, 438.15, 30.48)
wires_str += make_wire(438.15, 30.48, 433.07, 30.48)
wires_str += make_global_label("VBAT_SW", "bidirectional", 433.07, 30.48, rot=180)

# C_IN_3V3 Pin 2 to GND
wires_str += make_wire(438.15, 38.10, 438.15, 40.64)
wires_str += make_global_label("GND", "bidirectional", 438.15, 40.64, rot=270)

# EN tied to VIN
wires_str += make_wire(445.77, 39.37, 441.96, 39.37)
wires_str += make_wire(441.96, 39.37, 441.96, 30.48)

# GND Pin 1 to GND
wires_str += make_wire(455.93, 44.45, 455.93, 46.99)
wires_str += make_global_label("GND", "bidirectional", 455.93, 46.99, rot=270)

# SW Pin 2 to L_3V3 Pin 1 (473.71, 34.29)
wires_str += make_wire(466.09, 34.29, 473.71, 34.29)

# VBST Pin 6 (466.09, 36.83) to C_BST Pin 1 (466.09, 41.91)
wires_str += make_wire(466.09, 36.83, 466.09, 41.91)
# C_BST Pin 2 (473.71, 41.91) to SW node (473.71, 34.29)
wires_str += make_wire(473.71, 41.91, 473.71, 34.29)

# Inductor L_3V3 Pin 2 (481.33, 34.29) to +3V3 rail
wires_str += make_wire(481.33, 34.29, 514.35, 34.29)
wires_str += make_global_label("+3V3", "bidirectional", 488.95, 34.29, rot=0)

# Feedback divider: +3V3 to R_FB1 Pin 1 (486.41, 41.91)
wires_str += make_wire(486.41, 34.29, 486.41, 41.91)
# VFB Pin 4 (466.09, 39.37) to R_FB1/R_FB2 junction (486.41, 51.435)
wires_str += make_wire(466.09, 39.37, 478.79, 39.37)
wires_str += make_wire(478.79, 39.37, 478.79, 51.435)
wires_str += make_wire(478.79, 51.435, 486.41, 51.435)
wires_str += make_wire(486.41, 49.53, 486.41, 53.34)
# R_FB2 Pin 2 (486.41, 60.96) to GND
wires_str += make_wire(486.41, 60.96, 486.41, 63.50)
wires_str += make_global_label("GND", "bidirectional", 486.41, 63.50, rot=270)

# Output capacitors (495.30, 502.92)
for xpos in [495.30, 502.92]:
    wires_str += make_wire(xpos, 34.29, xpos, 41.91)
wires_str += make_wire(495.30, 49.53, 502.92, 49.53)
wires_str += make_wire(495.30, 49.53, 495.30, 52.07)
wires_str += make_global_label("GND", "bidirectional", 495.30, 52.07, rot=270)

# Indicator LED
wires_str += make_wire(509.27, 34.29, 509.27, 38.10)
wires_str += make_wire(509.27, 45.72, 509.27, 48.26)
wires_str += make_wire(509.27, 55.88, 509.27, 58.42)
wires_str += make_global_label("GND", "bidirectional", 509.27, 58.42, rot=270)

# Ferrite bead to Vision rail +3V3_VIS
wires_str += make_wire(521.97, 34.29, 528.32, 34.29)
wires_str += make_global_label("+3V3_VIS", "bidirectional", 528.32, 34.29, rot=0)

# ==========================================
# Section 8: USB Multiplexer & Mode Switch
# ==========================================
# C_USB_SW at (64.77, 44.45)
symbols_str += make_symbol("Device:C", "C_USB_SW", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 64.77, 44.45)
symbols_str += make_symbol("Device:R", "R_OE_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 35.56, 59.69)
symbols_str += make_symbol("Device:R", "R_SEL_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 41.91, 64.77)

# VCC Pin 1 (55.88, 44.45) to +3V3 and C_USB_SW Pin 1 (64.77, 40.64)
wires_str += make_wire(55.88, 44.45, 64.77, 44.45)
wires_str += make_wire(64.77, 44.45, 64.77, 40.64)
wires_str += make_global_label("+3V3", "bidirectional", 55.88, 44.45, rot=180)

# C_USB_SW Pin 2 (64.77, 48.26) to GND
wires_str += make_wire(64.77, 48.26, 64.77, 50.80)
wires_str += make_global_label("GND", "bidirectional", 64.77, 50.80, rot=270)

# GND Pin 5 (55.88, 64.77) to GND
wires_str += make_wire(55.88, 64.77, 55.88, 67.31)
wires_str += make_global_label("GND", "bidirectional", 55.88, 67.31, rot=270)

# Input D+/D- from USB connector J1
wires_str += make_wire(45.72, 49.53, 43.18, 49.53)
wires_str += make_global_label("USB_D+", "bidirectional", 43.18, 49.53, rot=180)
wires_str += make_wire(45.72, 52.07, 43.18, 52.07)
wires_str += make_global_label("USB_D-", "bidirectional", 43.18, 52.07, rot=180)

# Channel 1: MAIN ESP32-S3 (HSD1+/HSD1-)
wires_str += make_wire(66.04, 57.15, 68.58, 57.15)
wires_str += make_global_label("MAIN_USB_D+", "bidirectional", 68.58, 57.15, rot=0)
wires_str += make_wire(66.04, 59.69, 68.58, 59.69)
wires_str += make_global_label("MAIN_USB_D-", "bidirectional", 68.58, 59.69, rot=0)

# Channel 2: VISION ESP32-S3 (HSD2+/HSD2-)
wires_str += make_wire(66.04, 49.53, 68.58, 49.53)
wires_str += make_global_label("VIS_USB_D+", "bidirectional", 68.58, 49.53, rot=0)
wires_str += make_wire(66.04, 52.07, 68.58, 52.07)
wires_str += make_global_label("VIS_USB_D-", "bidirectional", 68.58, 52.07, rot=0)

# Control lines:
# ~OE Pin 10 (45.72, 57.15) to pull-down R_OE_PD (35.56, 59.69)
wires_str += make_wire(45.72, 57.15, 35.56, 57.15)
wires_str += make_wire(35.56, 57.15, 35.56, 55.88)
wires_str += make_wire(35.56, 63.50, 35.56, 66.04)
wires_str += make_global_label("GND", "bidirectional", 35.56, 66.04, rot=270)
wires_str += make_global_label("USB_SW_OE", "bidirectional", 40.64, 57.15, rot=180)

# SEL Pin 2 (45.72, 59.69) to pull-down R_SEL_PD (41.91, 64.77)
wires_str += make_wire(45.72, 59.69, 41.91, 59.69)
wires_str += make_wire(41.91, 59.69, 41.91, 60.96)
wires_str += make_wire(41.91, 68.58, 41.91, 71.12)
wires_str += make_global_label("GND", "bidirectional", 41.91, 71.12, rot=270)
wires_str += make_global_label("USB_SW_SEL", "bidirectional", 41.91, 59.69, rot=180)

# SW_USB_MODE wiring:
# Common Pin 3 (50.80, 69.85) to +3V3
wires_str += make_wire(50.80, 69.85, 45.72, 69.85)
wires_str += make_global_label("+3V3", "bidirectional", 45.72, 69.85, rot=180)

# Pos 1 (MAIN): Pin 1 (60.96, 67.31) -> not connected (default pulled low)
wires_str += make_no_connect(60.96, 67.31)

# Pos 2 (CHARGE ONLY): Pin 2 (60.96, 69.85) -> connects to USB_SW_OE
wires_str += make_wire(60.96, 69.85, 66.04, 69.85)
wires_str += make_global_label("USB_SW_OE", "bidirectional", 66.04, 69.85, rot=0)

# Pos 3 (VISION): Pin 4 (60.96, 72.39) -> connects to USB_SW_SEL
wires_str += make_wire(60.96, 72.39, 66.04, 72.39)
wires_str += make_global_label("USB_SW_SEL", "bidirectional", 66.04, 72.39, rot=0)

# Power flags: ONLY for rails that need them (V_SERVO, +3V3, +3V3_VIS)
symbols_str += make_symbol("power:PWR_FLAG", "#FLG101", "PWR_FLAG", "", 44.45, 20.32)
symbols_str += make_symbol("power:PWR_FLAG", "#FLG102", "PWR_FLAG", "", 54.61, 20.32)
symbols_str += make_symbol("power:PWR_FLAG", "#FLG103", "PWR_FLAG", "", 64.77, 20.32)

wires_str += make_global_label("+3V3", "bidirectional", 44.45, 20.32, rot=0)
wires_str += make_global_label("+3V3_VIS", "bidirectional", 54.61, 20.32, rot=0)
wires_str += make_global_label("V_SERVO", "bidirectional", 64.77, 20.32, rot=0)

# Insert everything before sheet_instances
insert_marker = "\t(sheet_instances"
insert_at = text.rfind(insert_marker)
if insert_at == -1:
    raise ValueError("Could not find insert marker")

final_content = text[:insert_at] + symbols_str + wires_str + text[insert_at:]

with open(sch_path, 'w', encoding='utf-8') as f:
    f.write(final_content)

print(f"Successfully generated full schematic at {sch_path}")
