import re
import uuid
from pathlib import Path

sch_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch')

with open(sch_path, 'r', encoding='utf-8') as f:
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

# 3. Unify Servo Power Rails from V_SERVO_L and V_SERVO_R to V_SERVO
text = text.replace('(global_label "V_SERVO_L"', '(global_label "V_SERVO"')
text = text.replace('(global_label "V_SERVO_R"', '(global_label "V_SERVO"')

# 4. Update J_TOF1 Footprint
text = text.replace(
    '(property "Footprint" "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical"\n\t\t\t(at 480.06 444.5 0)',
    '(property "Footprint" "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical"\n\t\t\t(at 480.06 444.5 0)'
)

# 5. Fix Footprints on new ICs
text = text.replace('Texas_RNN0018A_VQFN-HR-18-1EP_3.5x3.5mm_P0.5mm', 'Texas_RNN0018A')
text = text.replace('SW_Slide_1P3T_CK_OS103011MS8QP1', 'SW_SP3T_PCM13')

# 6. Remove dangling wires in deleted regions
def is_deleted_region_wire(x1, y1, x2, y2):
    # Old buck converters: 290 <= x <= 420, 110 <= y <= 165
    if (290 <= x1 <= 420 and 110 <= y1 <= 165) or (290 <= x2 <= 420 and 110 <= y2 <= 165):
        return True
    # Old J2/J3 region: 40 <= x <= 165, 485 <= y <= 555
    if (40 <= x1 <= 165 and 485 <= y1 <= 555) or (40 <= x2 <= 165 and 485 <= y2 <= 555):
        return True
    return False

wires_removed = 0
for m in re.finditer(r'\t\(wire\b.*?\n\t\)', text, re.DOTALL):
    block = m.group(0)
    pts = re.findall(r'\(xy ([^ )]+) ([^ )]+)\)', block)
    if len(pts) == 2:
        x1, y1 = float(pts[0][0]), float(pts[0][1])
        x2, y2 = float(pts[1][0]), float(pts[1][1])
        if is_deleted_region_wire(x1, y1, x2, y2):
            text = text.replace(block, '')
            wires_removed += 1

print(f"Removed {wires_removed} wires in deleted regions.")

# Also remove old dangling labels in deleted J2/J3 region
labels_to_delete = {
    'VBUS_MAIN', 'VBUS_VIS', 'BOOT_VIS',
    'CAM_LED_PWM', 'CAM_LED_DRAIN'
}
for name in labels_to_delete:
    pattern = re.compile(r'\t\(global_label \"' + re.escape(name) + r'\".*?\n\t\)\n?', re.DOTALL)
    text = pattern.sub('', text)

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
\t\t\t(xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})
\t\t)
\t\t(stroke
\t\t\t(width 0)
\t\t\t(type default)
\t\t)
\t\t(uuid "{new_uuid()}")
\t)\n"""

def make_junction(x, y):
    return f"""\t(junction
\t\t(at {x:.2f} {y:.2f})
\t\t(diameter 0)
\t\t(color 0 0 0 0)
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
\t\t(at {x:.2f} {y:.2f})
\t\t(uuid "{new_uuid()}")
\t)\n"""

symbols_str = ""
wires_str = ""
junctions_str = ""
nc_str = ""

# ==========================================
# No-Connects on unused PCA9685 pins
# ==========================================
for base_y in [260.35, 349.25]:
    for dy in [5.08, 7.62, 10.16, 12.70, 15.24, 17.78, 20.32]:
        nc_str += make_no_connect(297.18, base_y + dy)
    nc_str += make_no_connect(261.62, base_y + 20.32)

# ==========================================
# Section 3: 10A Buck Passives
# ==========================================
symbols_str += make_symbol("Device:C", "C_IN_10A_1", "22uF", "Capacitor_SMD:C_1210_3225Metric", 314.96, 52.07)
symbols_str += make_symbol("Device:C", "C_IN_10A_2", "22uF", "Capacitor_SMD:C_1210_3225Metric", 307.34, 52.07)
symbols_str += make_symbol("Device:C", "C_VREG5_10A", "2.2uF", "Capacitor_SMD:C_0603_1608Metric", 312.42, 68.58)
symbols_str += make_symbol("Device:C", "C_SS_10A", "10nF", "Capacitor_SMD:C_0603_1608Metric", 320.04, 71.12)
symbols_str += make_symbol("Device:L", "L_SERVO_10A", "1.0uH_15A", "Inductor_SMD:L_Bourns_SRP1245A", 359.41, 52.07, rot=90)
symbols_str += make_symbol("Device:C", "C_BOOT_10A", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 350.52, 57.15, rot=90)
symbols_str += make_symbol("Device:R", "R_FB1_10A", "56k", "Resistor_SMD:R_0603_1608Metric", 364.49, 64.77)
symbols_str += make_symbol("Device:R", "R_FB2_10A", "6.8k", "Resistor_SMD:R_0603_1608Metric", 364.49, 76.20)
symbols_str += make_symbol("Device:C", "C_OUT_10A_1", "47uF", "Capacitor_SMD:C_1210_3225Metric", 374.65, 64.77)
symbols_str += make_symbol("Device:C", "C_OUT_10A_2", "47uF", "Capacitor_SMD:C_1210_3225Metric", 382.27, 64.77)
symbols_str += make_symbol("Device:C", "C_OUT_10A_3", "47uF", "Capacitor_SMD:C_1210_3225Metric", 389.89, 64.77)
symbols_str += make_symbol("Device:R", "R_LED_5V5", "1.5k", "Resistor_SMD:R_0603_1608Metric", 396.24, 60.96)
symbols_str += make_symbol("Device:LED", "LED_5V5", "Green", "LED_SMD:LED_0603_1608Metric", 396.24, 71.12, rot=90)

# Section 3 Wires
# VIN & EN
wires_str += make_wire(325.12, 52.07, 325.12, 48.26)
wires_str += make_wire(325.12, 48.26, 314.96, 48.26)
wires_str += make_wire(314.96, 48.26, 307.34, 48.26)
wires_str += make_wire(307.34, 48.26, 304.80, 48.26)
wires_str += make_global_label("VBAT_SW", "bidirectional", 304.80, 48.26, rot=180)
junctions_str += make_junction(314.96, 48.26)
junctions_str += make_junction(307.34, 48.26)

# EN to VIN
wires_str += make_wire(325.12, 57.15, 320.04, 57.15)
wires_str += make_wire(320.04, 57.15, 320.04, 48.26)
wires_str += make_wire(320.04, 48.26, 325.12, 48.26)
junctions_str += make_junction(320.04, 48.26)

# C_IN Ground
wires_str += make_wire(307.34, 55.88, 314.96, 55.88)
wires_str += make_wire(314.96, 55.88, 314.96, 58.42)
wires_str += make_global_label("GND", "bidirectional", 314.96, 58.42, rot=270)
junctions_str += make_junction(314.96, 55.88)

# MODE to GND
wires_str += make_wire(325.12, 62.23, 317.50, 62.23)
wires_str += make_global_label("GND", "bidirectional", 317.50, 62.23, rot=180)

# VREG5 bypass
wires_str += make_wire(325.12, 64.77, 312.42, 64.77)
wires_str += make_wire(312.42, 72.39, 312.42, 74.93)
wires_str += make_global_label("GND", "bidirectional", 312.42, 74.93, rot=270)

# SS soft-start
wires_str += make_wire(325.12, 67.31, 320.04, 67.31)
wires_str += make_wire(320.04, 74.93, 320.04, 77.47)
wires_str += make_global_label("GND", "bidirectional", 320.04, 77.47, rot=270)

# AGND & PGND
wires_str += make_wire(332.74, 77.47, 337.82, 77.47)
wires_str += make_wire(337.82, 77.47, 337.82, 82.55)
wires_str += make_global_label("GND", "bidirectional", 337.82, 82.55, rot=270)
junctions_str += make_junction(337.82, 77.47)

# SW node
wires_str += make_wire(345.44, 52.07, 355.60, 52.07)

# Inductor output to V_SERVO rail
wires_str += make_wire(363.22, 52.07, 364.49, 52.07)
wires_str += make_wire(364.49, 52.07, 374.65, 52.07)
wires_str += make_wire(374.65, 52.07, 382.27, 52.07)
wires_str += make_wire(382.27, 52.07, 389.89, 52.07)
wires_str += make_wire(389.89, 52.07, 396.24, 52.07)
wires_str += make_global_label("V_SERVO", "bidirectional", 396.24, 52.07, rot=0)

junctions_str += make_junction(364.49, 52.07)
junctions_str += make_junction(374.65, 52.07)
junctions_str += make_junction(382.27, 52.07)
junctions_str += make_junction(389.89, 52.07)

# BOOT node
wires_str += make_wire(345.44, 57.15, 346.71, 57.15)
wires_str += make_wire(354.33, 57.15, 354.33, 52.07)
junctions_str += make_junction(354.33, 52.07)

# PGOOD no-connect
nc_str += make_no_connect(345.44, 67.31)

# Feedback divider
wires_str += make_wire(364.49, 52.07, 364.49, 60.96)
wires_str += make_wire(345.44, 62.23, 358.14, 62.23)
wires_str += make_wire(358.14, 62.23, 358.14, 70.49)
wires_str += make_wire(358.14, 70.49, 364.49, 70.49)
wires_str += make_wire(364.49, 68.58, 364.49, 72.39)
junctions_str += make_junction(364.49, 70.49)

wires_str += make_wire(364.49, 80.01, 364.49, 82.55)
wires_str += make_global_label("GND", "bidirectional", 364.49, 82.55, rot=270)

# Output capacitors (374.65, 382.27, 389.89)
for xp in [374.65, 382.27, 389.89]:
    wires_str += make_wire(xp, 52.07, xp, 60.96)
wires_str += make_wire(374.65, 68.58, 382.27, 68.58)
wires_str += make_wire(382.27, 68.58, 389.89, 68.58)
wires_str += make_wire(374.65, 68.58, 374.65, 71.12)
wires_str += make_global_label("GND", "bidirectional", 374.65, 71.12, rot=270)
junctions_str += make_junction(374.65, 68.58)
junctions_str += make_junction(382.27, 68.58)
junctions_str += make_junction(389.89, 68.58)

# Output Indicator LED
wires_str += make_wire(396.24, 52.07, 396.24, 57.15)
wires_str += make_wire(396.24, 64.77, 396.24, 67.31)
wires_str += make_wire(396.24, 74.93, 396.24, 77.47)
wires_str += make_global_label("GND", "bidirectional", 396.24, 77.47, rot=270)

# ==========================================
# Section 4: 3A 3.3V Buck Passives & Wires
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

# Section 4 Wires
# VIN
wires_str += make_wire(445.77, 34.29, 445.77, 30.48)
wires_str += make_wire(445.77, 30.48, 438.15, 30.48)
wires_str += make_wire(438.15, 30.48, 433.07, 30.48)
wires_str += make_global_label("VBAT_SW", "bidirectional", 433.07, 30.48, rot=180)
junctions_str += make_junction(438.15, 30.48)

# EN tie to VIN
wires_str += make_wire(445.77, 39.37, 441.96, 39.37)
wires_str += make_wire(441.96, 39.37, 441.96, 30.48)
wires_str += make_wire(441.96, 30.48, 445.77, 30.48)
junctions_str += make_junction(441.96, 30.48)

# C_IN Ground
wires_str += make_wire(438.15, 38.10, 438.15, 40.64)
wires_str += make_global_label("GND", "bidirectional", 438.15, 40.64, rot=270)

# GND Pin 1
wires_str += make_wire(455.93, 44.45, 455.93, 46.99)
wires_str += make_global_label("GND", "bidirectional", 455.93, 46.99, rot=270)

# SW to L_3V3
wires_str += make_wire(466.09, 34.29, 473.71, 34.29)

# VBST to C_BST
wires_str += make_wire(466.09, 36.83, 466.09, 41.91)
wires_str += make_wire(473.71, 41.91, 473.71, 34.29)
junctions_str += make_junction(473.71, 34.29)

# +3V3 Output rail
wires_str += make_wire(481.33, 34.29, 486.41, 34.29)
wires_str += make_wire(486.41, 34.29, 495.30, 34.29)
wires_str += make_wire(495.30, 34.29, 502.92, 34.29)
wires_str += make_wire(502.92, 34.29, 509.27, 34.29)
wires_str += make_wire(509.27, 34.29, 514.35, 34.29)
wires_str += make_global_label("+3V3", "bidirectional", 488.95, 34.29, rot=0)

junctions_str += make_junction(486.41, 34.29)
junctions_str += make_junction(495.30, 34.29)
junctions_str += make_junction(502.92, 34.29)
junctions_str += make_junction(509.27, 34.29)

# Feedback divider
wires_str += make_wire(486.41, 34.29, 486.41, 41.91)
wires_str += make_wire(466.09, 39.37, 478.79, 39.37)
wires_str += make_wire(478.79, 39.37, 478.79, 51.44)
wires_str += make_wire(478.79, 51.44, 486.41, 51.44)
wires_str += make_wire(486.41, 49.53, 486.41, 53.34)
junctions_str += make_junction(486.41, 51.44)

wires_str += make_wire(486.41, 60.96, 486.41, 63.50)
wires_str += make_global_label("GND", "bidirectional", 486.41, 63.50, rot=270)

# Output capacitors (495.30, 502.92)
wires_str += make_wire(495.30, 34.29, 495.30, 41.91)
wires_str += make_wire(502.92, 34.29, 502.92, 41.91)
wires_str += make_wire(495.30, 49.53, 502.92, 49.53)
wires_str += make_wire(495.30, 49.53, 495.30, 52.07)
wires_str += make_global_label("GND", "bidirectional", 495.30, 52.07, rot=270)
junctions_str += make_junction(495.30, 49.53)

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
symbols_str += make_symbol("Device:C", "C_USB_SW", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 64.77, 44.45)
symbols_str += make_symbol("Device:R", "R_OE_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 35.56, 59.69)
symbols_str += make_symbol("Device:R", "R_SEL_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 41.91, 64.77)

# VCC Pin 1 (55.88, 44.45) to +3V3 and C_USB_SW Pin 1 (64.77, 40.64)
wires_str += make_wire(55.88, 44.45, 64.77, 44.45)
wires_str += make_wire(64.77, 44.45, 64.77, 40.64)
wires_str += make_global_label("+3V3", "bidirectional", 55.88, 44.45, rot=180)
junctions_str += make_junction(64.77, 44.45)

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
nc_str += make_no_connect(60.96, 67.31)

# Pos 2 (CHARGE ONLY): Pin 2 (60.96, 69.85) -> connects to USB_SW_OE
wires_str += make_wire(60.96, 69.85, 66.04, 69.85)
wires_str += make_global_label("USB_SW_OE", "bidirectional", 66.04, 69.85, rot=0)

# Pos 3 (VISION): Pin 4 (60.96, 72.39) -> connects to USB_SW_SEL
wires_str += make_wire(60.96, 72.39, 66.04, 72.39)
wires_str += make_global_label("USB_SW_SEL", "bidirectional", 66.04, 72.39, rot=0)

# ==========================================
# Power Flags: Driven Rails
# ==========================================
symbols_str += make_symbol("power:PWR_FLAG", "#FLG101", "PWR_FLAG", "", 44.45, 20.32)
symbols_str += make_symbol("power:PWR_FLAG", "#FLG102", "PWR_FLAG", "", 54.61, 20.32)
symbols_str += make_symbol("power:PWR_FLAG", "#FLG103", "PWR_FLAG", "", 64.77, 20.32)
symbols_str += make_symbol("power:PWR_FLAG", "#FLG104", "PWR_FLAG", "", 74.93, 20.32)

wires_str += make_global_label("+3V3", "bidirectional", 44.45, 20.32, rot=0)
wires_str += make_global_label("+3V3_VIS", "bidirectional", 54.61, 20.32, rot=0)
wires_str += make_global_label("V_SERVO", "bidirectional", 64.77, 20.32, rot=0)
wires_str += make_global_label("VBUS", "bidirectional", 74.93, 20.32, rot=0)

# Insert everything before sheet_instances
insert_marker = "\t(sheet_instances"
insert_at = text.rfind(insert_marker)
if insert_at == -1:
    raise ValueError("Could not find insert marker")

final_content = text[:insert_at] + symbols_str + wires_str + junctions_str + nc_str + text[insert_at:]

with open(sch_path, 'w', encoding='utf-8') as f:
    f.write(final_content)

print(f"Successfully generated pristine schematic at {sch_path}")
