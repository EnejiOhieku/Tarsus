import re
import uuid
import math
import shutil
import subprocess
from pathlib import Path

bak_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch.bak')
out_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch')

with open(bak_path, 'r', encoding='utf-8') as f:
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
    '(property "Footprint" "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical"\n\t\t\t(at 88.9 444.5 0)',
    '(property "Footprint" "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical"\n\t\t\t(at 88.9 444.5 0)'
)

# 5. List of symbols to delete
symbols_to_delete = {
    # AUX ports
    'J_AUX1', 'J_AUX2', 'J_AUX3', 'J_AUX4', 'J_AUX5', 'J_AUX6',
    # Old USB ports & CC resistors
    'J2', 'J3', 'R_CC3', 'R_CC4', 'R_VIS_CC1', 'R_VIS_CC2',
    'C_VBUS_MAIN1', 'C_VBUS_VIS1', 'SW_VIS_RST1',
    # Old LDOs and their passives
    'U4', 'U_LDO_VIS1', 'C_3V3_1', 'C_3V3_2', 'R_3V3_LED1', 'LED_3V3',
    # Old dual XL4015 buck converters and their passives
    'U3_L1', 'U3_R1',
    'C_IN_L1', 'C_IN_L2', 'C_IN_R1', 'C_IN_R2',
    'D_L1', 'D_R1', 'L_L1', 'L_R1',
    'R_FB1_L1', 'R_FB2_L1', 'R_FB1_R1', 'R_FB2_R1',
    'C_OUT_L1', 'C_OUT_L2', 'C_OUT_R1', 'C_OUT_R2',
    'LED_5V_L1', 'LED_5V_R1', 'R_LED_L1', 'R_LED_R1'
}

# Delete obsolete symbols
del_count = 0
for ref in symbols_to_delete:
    pattern = re.compile(r'\t\(symbol\b.*?\b\(property \"Reference\" \"' + re.escape(ref) + r'\".*?\n\t\)\n?', re.DOTALL)
    m = pattern.search(text)
    if m:
        text = text[:m.start()] + text[m.end():]
        del_count += 1

print(f"Deleted {del_count} obsolete symbols.")

# 6. Delete old dangling labels
labels_to_delete = {
    'PWM_L_9', 'PWM_L_10', 'PWM_L_11',
    'PWM_R_9', 'PWM_R_10', 'PWM_R_11',
    'VBUS_MAIN', 'VBUS_VIS', 'BOOT_VIS',
    'CAM_LED_PWM', 'CAM_LED_DRAIN'
}

for name in labels_to_delete:
    pattern = re.compile(r'\t\(global_label \"' + re.escape(name) + r'\".*?\n\t\)\n?', re.DOTALL)
    text = pattern.sub('', text)

# Delete old wires in deleted regions
def is_deleted_region_wire(x1, y1, x2, y2):
    # Old buck converters: 290 <= x <= 420, 110 <= y <= 165
    if (290 <= x1 <= 420 and 110 <= y1 <= 165) or (290 <= x2 <= 420 and 110 <= y2 <= 165):
        return True
    # Old J2/J3 region: 55 <= x <= 160, 485 <= y <= 555
    if (55 <= x1 <= 160 and 485 <= y1 <= 555) or (55 <= x2 <= 160 and 485 <= y2 <= 555):
        return True
    # Old 3.3V LDO region: 440 <= x <= 500, 30 <= y <= 60
    if (440 <= x1 <= 500 and 30 <= y1 <= 60) or (440 <= x2 <= 500 and 30 <= y2 <= 60):
        return True
    return False

wires_removed = 0
new_wires = []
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

# Helper functions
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
    elif "Texas_RNN0018A" in fp or lib_id == "Regulator_Switching:TPS568215RNN":
        # 18 pins
        pin_lines = "\n".join([f'\t\t(pin "{i}"\n\t\t\t(uuid "{new_uuid()}")\n\t\t)' for i in range(1, 19)])
        pin_block = pin_lines
    elif "SOT-23-6" in fp or lib_id == "Regulator_Switching:TPS563200":
        # 6 pins
        pin_lines = "\n".join([f'\t\t(pin "{i}"\n\t\t\t(uuid "{new_uuid()}")\n\t\t)' for i in range(1, 7)])
        pin_block = pin_lines
    elif "MSOP-10" in fp or lib_id == "Interface_USB:FSUSB42MUX":
        # 10 pins
        pin_lines = "\n".join([f'\t\t(pin "{i}"\n\t\t\t(uuid "{new_uuid()}")\n\t\t)' for i in range(1, 11)])
        pin_block = pin_lines
    elif "SW_SP3T" in fp or lib_id == "Switch:SW_SP3T":
        # 4 pins
        pin_lines = "\n".join([f'\t\t(pin "{i}"\n\t\t\t(uuid "{new_uuid()}")\n\t\t)' for i in range(1, 5)])
        pin_block = pin_lines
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
# 7. Add No-Connects on unused PCA9685 pins
# ==========================================
# U5 (PCA9685PW) at (279.4, 260.35)
# U6 (PCA9685PW) at (279.4, 351.79)
# Pin 16 (LED9): (297.18, 265.43 / 356.87)
# Pin 17 (LED10): (297.18, 267.97 / 359.41)
# Pin 18 (LED11): (297.18, 270.51 / 361.95)
# Pin 19 (LED12): (297.18, 273.05 / 364.49)
# Pin 20 (LED13): (297.18, 275.59 / 367.03)
# Pin 21 (LED14): (297.18, 278.13 / 369.57)
# Pin 22 (LED15): (297.18, 280.67 / 372.11)
# Pin 25 (EXTCLK): (261.62, 280.67 / 372.11)
for base_y in [260.35, 351.79]:
    for dy in [5.08, 7.62, 10.16, 12.70, 15.24, 17.78, 20.32]:
        nc_str += make_no_connect(297.18, base_y + dy)
    nc_str += make_no_connect(261.62, base_y + 20.32)

# ==========================================
# 8. Section 3: 10A Synchronous Buck (TPS568215RNN)
# ==========================================
# IC: U_BUCK_10A at (335.28, 62.23)
symbols_str += make_symbol("Regulator_Switching:TPS568215RNN", "U_BUCK_10A", "TPS568215_5V5_10A", "Package_DFN_QFN:Texas_RNN0018A", 335.28, 62.23)

# Passives:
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

# Section 3 Wires & Junctions:
# VIN & EN
wires_str += make_wire(325.12, 52.07, 325.12, 48.26)
wires_str += make_wire(325.12, 48.26, 314.96, 48.26)
wires_str += make_wire(314.96, 48.26, 307.34, 48.26)
wires_str += make_wire(307.34, 48.26, 304.80, 48.26)
wires_str += make_global_label("VBAT_SW", "bidirectional", 304.80, 48.26, rot=180)
junctions_str += make_junction(314.96, 48.26)
junctions_str += make_junction(307.34, 48.26)

# EN tie to VIN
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
wires_str += make_wire(312.42, 64.77, 312.42, 64.77) # Pin 1 of C_VREG5 is at (312.42, 64.77)
wires_str += make_wire(312.42, 72.39, 312.42, 74.93)
wires_str += make_global_label("GND", "bidirectional", 312.42, 74.93, rot=270)

# SS soft-start
wires_str += make_wire(325.12, 67.31, 320.04, 67.31) # Pin 1 of C_SS is at (320.04, 67.31)
wires_str += make_wire(320.04, 74.93, 320.04, 77.47)
wires_str += make_global_label("GND", "bidirectional", 320.04, 77.47, rot=270)

# AGND & PGND
wires_str += make_wire(332.74, 77.47, 337.82, 77.47)
wires_str += make_wire(337.82, 77.47, 337.82, 82.55)
wires_str += make_global_label("GND", "bidirectional", 337.82, 82.55, rot=270)
junctions_str += make_junction(337.82, 77.47)

# SW node: U_BUCK Pin 6, 7 (345.44, 52.07) to L_SERVO Pin 1 (355.60, 52.07)
wires_str += make_wire(345.44, 52.07, 355.60, 52.07)

# Inductor output: L_SERVO Pin 2 (363.22, 52.07) to V_SERVO rail
wires_str += make_wire(363.22, 52.07, 374.65, 52.07)
wires_str += make_wire(374.65, 52.07, 382.27, 52.07)
wires_str += make_wire(382.27, 52.07, 389.89, 52.07)
wires_str += make_wire(389.89, 52.07, 396.24, 52.07)
wires_str += make_global_label("V_SERVO", "bidirectional", 396.24, 52.07, rot=0)

junctions_str += make_junction(364.49, 52.07)
junctions_str += make_junction(374.65, 52.07)
junctions_str += make_junction(382.27, 52.07)
junctions_str += make_junction(389.89, 52.07)

# BOOT node: U_BUCK Pin 1 (345.44, 57.15) to C_BOOT Pin 1 (346.71, 57.15)
wires_str += make_wire(345.44, 57.15, 346.71, 57.15)
# C_BOOT Pin 2 (354.33, 57.15) to SW node (354.33, 52.07)
wires_str += make_wire(354.33, 57.15, 354.33, 52.07)
junctions_str += make_junction(354.33, 52.07)

# PGOOD no-connect
nc_str += make_no_connect(345.44, 67.31)

# Feedback divider:
# V_SERVO tap at 364.49 to R_FB1 Pin 1 (364.49, 60.96)
wires_str += make_wire(364.49, 52.07, 364.49, 60.96)
# FB Pin 13 (345.44, 62.23) to R_FB1/R_FB2 junction (364.49, 70.485)
wires_str += make_wire(345.44, 62.23, 358.14, 62.23)
wires_str += make_wire(358.14, 62.23, 358.14, 70.49)
wires_str += make_wire(358.14, 70.49, 364.49, 70.49)
wires_str += make_wire(364.49, 68.58, 364.49, 72.39)
junctions_str += make_junction(364.49, 70.49)
# R_FB2 Pin 2 (364.49, 80.01) to GND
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
# 9. Section 4: 3A 3.3V Buck (TPS563200)
# ==========================================
# IC: U_REG_3V3 at (455.93, 36.83)
symbols_str += make_symbol("Regulator_Switching:TPS563200", "U_REG_3V3", "TPS563200_3V3_3A", "Package_TO_SOT_SMD:SOT-23-6", 455.93, 36.83)

# Passives:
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

# Section 4 Wires & Junctions:
# VIN Pin 3 (445.77, 34.29) to VBAT_SW
wires_str += make_wire(445.77, 34.29, 445.77, 30.48)
wires_str += make_wire(445.77, 30.48, 438.15, 30.48)
wires_str += make_wire(438.15, 30.48, 433.07, 30.48)
wires_str += make_global_label("VBAT_SW", "bidirectional", 433.07, 30.48, rot=180)
junctions_str += make_junction(438.15, 30.48)

# EN Pin 5 (445.77, 39.37) tie to VIN
wires_str += make_wire(445.77, 39.37, 441.96, 39.37)
wires_str += make_wire(441.96, 39.37, 441.96, 30.48)
wires_str += make_wire(441.96, 30.48, 445.77, 30.48)
junctions_str += make_junction(441.96, 30.48)

# C_IN Ground
wires_str += make_wire(438.15, 38.10, 438.15, 40.64)
wires_str += make_global_label("GND", "bidirectional", 438.15, 40.64, rot=270)

# GND Pin 1 (455.93, 44.45)
wires_str += make_wire(455.93, 44.45, 455.93, 46.99)
wires_str += make_global_label("GND", "bidirectional", 455.93, 46.99, rot=270)

# SW Pin 2 (466.09, 34.29) to L_3V3 Pin 1 (473.71, 34.29)
wires_str += make_wire(466.09, 34.29, 473.71, 34.29)

# VBST Pin 6 (466.09, 36.83) to C_BST Pin 1 (466.09, 41.91)
wires_str += make_wire(466.09, 36.83, 466.09, 41.91)
# C_BST Pin 2 (473.71, 41.91) to SW node (473.71, 34.29)
wires_str += make_wire(473.71, 41.91, 473.71, 34.29)
junctions_str += make_junction(473.71, 34.29)

# Output rail +3V3: L_3V3 Pin 2 (481.33, 34.29) to FB_VIS Pin 1 (514.35, 34.29)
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

# Feedback divider: R_FB1 Pin 1 is at (486.41, 41.91)
wires_str += make_wire(486.41, 34.29, 486.41, 41.91)
# VFB Pin 4 (466.09, 39.37) to divider tap (486.41, 51.435)
wires_str += make_wire(466.09, 39.37, 478.79, 39.37)
wires_str += make_wire(478.79, 39.37, 478.79, 51.44)
wires_str += make_wire(478.79, 51.44, 486.41, 51.44)
wires_str += make_wire(486.41, 49.53, 486.41, 53.34)
junctions_str += make_junction(486.41, 51.44)
# R_FB2 Pin 2 (486.41, 60.96) to GND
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
# 10. Section 8: USB Multiplexer & Mode Switch
# ==========================================
# IC: U_USB_SW at (55.88, 54.61)
symbols_str += make_symbol("Interface_USB:FSUSB42MUX", "U_USB_SW", "FSUSB42MUX", "Package_SO:MSOP-10_3x3mm_P0.5mm", 55.88, 54.61)
# Switch: SW_USB_MODE at (55.88, 69.85)
symbols_str += make_symbol("Switch:SW_SP3T", "SW_USB_MODE", "SW_SP3T", "Button_Switch_SMD:SW_SP3T_PCM13", 55.88, 69.85)

# Passives:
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
# 11. Power Flags: Driven Rails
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

with open(out_path, 'w', encoding='utf-8') as f:
    f.write(final_content)

print(f"Successfully generated pristine schematic at {out_path}")
