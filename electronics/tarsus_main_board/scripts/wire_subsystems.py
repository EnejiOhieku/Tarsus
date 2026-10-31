import re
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
# U1 pins are at (119.38, 285.75) and (119.38, 288.29)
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
\t\t\t(xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})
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
\t\t(at {x:.2f} {y:.2f} {rot})
\t\t(fields_autoplaced yes)
\t\t(effects
\t\t\t(font
\t\t\t\t(size 1.27 1.27)
\t\t\t)
\t\t\t(justify {justify})
\t\t)
\t\t(uuid "{new_uuid()}")
\t\t(property "Intersheetrefs" "${{INTERSHEET_REFS}}"
\t\t\t(at {x:.2f} {y:.2f} {rot})
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t\t(hide yes)
\t\t\t)
\t\t)
\t)
"""

def make_label(name, x, y, rot=0):
    return f"""\t(label "{name}"
\t\t(at {x:.2f} {y:.2f} {rot})
\t\t(fields_autoplaced yes)
\t\t(effects
\t\t\t(font
\t\t\t\t(size 1.27 1.27)
\t\t\t)
\t\t\t(justify left)
\t\t)
\t\t(uuid "{new_uuid()}")
\t)
"""

def make_no_connect(x, y):
    return f"""\t(no_connect
\t\t(at {x:.2f} {y:.2f})
\t\t(uuid "{new_uuid()}")
\t)
"""

def make_symbol(lib_id, ref, val, fp, x, y, rot=0):
    p1_u = new_uuid()
    p2_u = new_uuid()
    sym_u = new_uuid()
    pin_str = f"""\t\t(pin "1"
\t\t\t(uuid "{p1_u}")
\t\t)
\t\t(pin "2"
\t\t\t(uuid "{p2_u}")
\t\t)""" if lib_id != "power:PWR_FLAG" else f"""\t\t(pin "1"
\t\t\t(uuid "{p1_u}")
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
\t\t\t(at {x:.2f} {y-3.81:.2f} {rot})
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Value" "{val}"
\t\t\t(at {x:.2f} {y+3.81:.2f} {rot})
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Footprint" "{fp}"
\t\t\t(at {x:.2f} {y:.2f} {rot})
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Datasheet" "~"
\t\t\t(at {x:.2f} {y:.2f} {rot})
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
\t\t(property "Description" ""
\t\t\t(at {x:.2f} {y:.2f} {rot})
\t\t\t(hide yes)
\t\t\t(show_name no)
\t\t\t(do_not_autoplace no)
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t)
\t\t\t)
\t\t)
{pin_str}
\t\t(instances
\t\t\t(project "tarsus_main_board"
\t\t\t\t(path "/44f02a75-3141-486c-ae96-cf48718534a3"
\t\t\t\t\t(reference "{ref}")
\t\t\t\t\t(unit 1)
\t\t\t\t)
\t\t\t)
\t\t)
\t)
"""

elements = []

# ==========================================
# SECTION 3: 10A BUCK CONVERTER (TPS568215RNN)
# U_BUCK_10A at (335.28, 62.23)
# ==========================================

# 1. Input capacitors C_IN_10A_1, C_IN_10A_2 (22uF 25V 1210)
elements.append(make_symbol("Device:C", "C_IN_10A_1", "22uF", "Capacitor_SMD:C_1210_3225Metric", 315.00, 52.07))
elements.append(make_symbol("Device:C", "C_IN_10A_2", "22uF", "Capacitor_SMD:C_1210_3225Metric", 307.00, 52.07))
# VIN wiring: pin 1 is at y=48.26, pin 2 is at y=55.88
elements.append(make_wire(307.00, 48.26, 315.00, 48.26))
elements.append(make_wire(315.00, 48.26, 325.12, 48.26))
elements.append(make_wire(325.12, 48.26, 325.12, 52.07)) # To U_BUCK_10A VIN (pins 2, 11)
elements.append(make_global_label("VBAT_SW", "input", 305.00, 48.26, rot=180))
# GND wiring
elements.append(make_wire(307.00, 55.88, 315.00, 55.88))
elements.append(make_global_label("GND", "passive", 315.00, 55.88, rot=0))

# 2. EN (pin 15 at 325.12, 57.15) to VIN
elements.append(make_wire(325.12, 57.15, 320.00, 57.15))
elements.append(make_wire(320.00, 57.15, 320.00, 48.26))
elements.append(make_wire(320.00, 48.26, 325.12, 48.26))

# 3. MODE (pin 18 at 325.12, 62.23) to GND (FCCM)
elements.append(make_wire(325.12, 62.23, 318.00, 62.23))
elements.append(make_global_label("GND", "passive", 318.00, 62.23, rot=180))

# 4. VREG5 (pin 17 at 325.12, 64.77) with C_VREG5_10A (2.2uF 0603)
elements.append(make_symbol("Device:C", "C_VREG5_10A", "2.2uF", "Capacitor_SMD:C_0603_1608Metric", 312.00, 68.58))
elements.append(make_wire(325.12, 64.77, 312.00, 64.77)) # to pin 1 (312, 64.77)
elements.append(make_global_label("GND", "passive", 312.00, 72.39, rot=0)) # pin 2 at 72.39

# 5. SS (pin 14 at 325.12, 67.31) with C_SS_10A (10nF 0603)
elements.append(make_symbol("Device:C", "C_SS_10A", "10nF", "Capacitor_SMD:C_0603_1608Metric", 320.00, 71.12))
elements.append(make_wire(325.12, 67.31, 320.00, 67.31)) # to pin 1 (320, 67.31)
elements.append(make_global_label("GND", "passive", 320.00, 74.93, rot=0)) # pin 2 at 74.93

# 6. PGND (337.82, 77.47) and AGND (332.74, 77.47)
elements.append(make_wire(332.74, 77.47, 337.82, 77.47))
elements.append(make_wire(335.28, 77.47, 335.28, 81.00))
elements.append(make_global_label("GND", "power_out", 335.28, 81.00, rot=270))

# 7. SW node (345.44, 52.07) to Inductor L_SERVO_10A (1.0uH 15A)
elements.append(make_symbol("Device:L", "L_SERVO_10A", "1.0uH_15A", "Inductor_SMD:L_Bourns_SRP1265A", 360.00, 52.07, rot=90))
elements.append(make_wire(345.44, 52.07, 356.19, 52.07)) # U_BUCK SW to pin 1
elements.append(make_wire(363.81, 52.07, 375.00, 52.07)) # pin 2 to V_SERVO bus
elements.append(make_global_label("V_SERVO", "output", 375.00, 52.07, rot=0))

# 8. BOOT (345.44, 57.15) with C_BOOT_10A (0.1uF 0603) to SW
elements.append(make_symbol("Device:C", "C_BOOT_10A", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 350.00, 57.15, rot=90))
elements.append(make_wire(345.44, 57.15, 346.19, 57.15)) # BOOT to pin 1
elements.append(make_wire(353.81, 57.15, 353.81, 52.07)) # pin 2 to SW wire

# 9. PGOOD (345.44, 67.31) -> No Connect
elements.append(make_no_connect(345.44, 67.31))

# 10. FB divider (56k / 6.8k -> 5.54V)
# FB pin 13 is at (345.44, 62.23)
elements.append(make_symbol("Device:R", "R_FB1_10A", "56k", "Resistor_SMD:R_0603_1608Metric", 365.00, 65.00))
elements.append(make_symbol("Device:R", "R_FB2_10A", "6.8k", "Resistor_SMD:R_0603_1608Metric", 365.00, 76.43))
elements.append(make_wire(365.00, 52.07, 365.00, 61.19)) # V_SERVO to R_FB1 pin 1
elements.append(make_wire(345.44, 62.23, 358.00, 62.23)) # U_BUCK FB to junction
elements.append(make_wire(358.00, 62.23, 358.00, 70.00))
elements.append(make_wire(358.00, 70.00, 365.00, 70.00))
elements.append(make_wire(365.00, 68.81, 365.00, 72.62)) # R_FB1 pin 2 to R_FB2 pin 1
elements.append(make_global_label("GND", "passive", 365.00, 80.24, rot=270)) # R_FB2 pin 2 to GND

# 11. Output Capacitors: C_OUT_10A_1, C_OUT_10A_2, C_OUT_10A_3 (47uF 10V 1210)
for idx, (ref, xpos) in enumerate([("C_OUT_10A_1", 375.00), ("C_OUT_10A_2", 382.00), ("C_OUT_10A_3", 389.00)]):
    elements.append(make_symbol("Device:C", ref, "47uF", "Capacitor_SMD:C_1210_3225Metric", xpos, 65.00))
    elements.append(make_wire(xpos, 52.07, xpos, 61.19)) # pin 1 to V_SERVO
    elements.append(make_global_label("GND", "passive", xpos, 68.81, rot=270)) # pin 2 to GND

# 12. Indicator LED: R_LED_5V5 (1.5k) and LED_5V5 (Green)
elements.append(make_symbol("Device:R", "R_LED_5V5", "1.5k", "Resistor_SMD:R_0603_1608Metric", 396.00, 61.00))
elements.append(make_symbol("Device:LED", "LED_5V5", "Green", "LED_SMD:LED_0603_1608Metric", 396.00, 71.00))
elements.append(make_wire(396.00, 52.07, 396.00, 57.19)) # V_SERVO to R_LED pin 1
elements.append(make_wire(396.00, 64.81, 396.00, 67.19)) # R_LED pin 2 to LED Anode (pin 2)
elements.append(make_global_label("GND", "passive", 396.00, 74.81, rot=270)) # LED Cathode (pin 1) to GND


# ==========================================
# SECTION 4: 3A 3.3V BUCK REGULATOR (TPS563200)
# U_REG_3V3 at (455.93, 36.83)
# ==========================================

# 1. C_IN_3V3 (10uF 25V 0805)
elements.append(make_symbol("Device:C", "C_IN_3V3", "10uF", "Capacitor_SMD:C_0805_2012Metric", 438.00, 34.29))
elements.append(make_wire(438.00, 30.48, 445.77, 30.48))
elements.append(make_wire(445.77, 30.48, 445.77, 34.29)) # To VIN (pin 3)
elements.append(make_global_label("VBAT_SW", "input", 435.00, 30.48, rot=180))
elements.append(make_global_label("GND", "passive", 438.00, 38.10, rot=270))

# 2. EN (pin 5 at 445.77, 39.37) to VIN
elements.append(make_wire(445.77, 39.37, 442.00, 39.37))
elements.append(make_wire(442.00, 39.37, 442.00, 30.48))

# 3. GND (pin 1 at 455.93, 44.45)
elements.append(make_global_label("GND", "power_out", 455.93, 44.45, rot=270))

# 4. SW node (pin 2 at 466.09, 34.29) to Inductor L_3V3 (2.2uH 4A)
elements.append(make_symbol("Device:L", "L_3V3", "2.2uH_4A", "Inductor_SMD:L_Bourns_SRP4020TA", 478.00, 34.29, rot=90))
elements.append(make_wire(466.09, 34.29, 474.19, 34.29)) # SW to pin 1
elements.append(make_wire(481.81, 34.29, 490.00, 34.29)) # pin 2 to +3V3 bus
elements.append(make_global_label("+3V3", "output", 490.00, 34.29, rot=0))

# 5. VBST (pin 6 at 466.09, 36.83) with C_BST_3V3 (0.1uF 0603) to SW
elements.append(make_symbol("Device:C", "C_BST_3V3", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 470.00, 42.00, rot=90))
elements.append(make_wire(466.09, 36.83, 466.19, 42.00))
elements.append(make_wire(473.81, 42.00, 473.81, 34.29)) # pin 2 to SW

# 6. VFB divider (33k / 10k -> 3.29V)
# VFB pin 4 at (466.09, 39.37)
elements.append(make_symbol("Device:R", "R_FB1_3V3", "33k", "Resistor_SMD:R_0603_1608Metric", 486.00, 46.00))
elements.append(make_symbol("Device:R", "R_FB2_3V3", "10k", "Resistor_SMD:R_0603_1608Metric", 486.00, 57.43))
elements.append(make_wire(486.00, 34.29, 486.00, 42.19)) # +3V3 to R_FB1 pin 1
elements.append(make_wire(466.09, 39.37, 478.00, 39.37)) # VFB to junction
elements.append(make_wire(478.00, 39.37, 478.00, 51.00))
elements.append(make_wire(478.00, 51.00, 486.00, 51.00))
elements.append(make_wire(486.00, 49.81, 486.00, 53.62)) # R_FB1 pin 2 to R_FB2 pin 1
elements.append(make_global_label("GND", "passive", 486.00, 61.24, rot=270)) # R_FB2 pin 2 to GND

# 7. Output Caps C_OUT_3V3_1, C_OUT_3V3_2 (22uF 10V 0805)
for ref, xpos in [("C_OUT_3V3_1", 495.00), ("C_OUT_3V3_2", 502.00)]:
    elements.append(make_symbol("Device:C", ref, "22uF", "Capacitor_SMD:C_0805_2012Metric", xpos, 46.00))
    elements.append(make_wire(xpos, 34.29, xpos, 42.19))
    elements.append(make_global_label("GND", "passive", xpos, 49.81, rot=270))

# 8. Indicator LED: R_LED_3V3 (1k) and LED_3V3 (Blue)
elements.append(make_symbol("Device:R", "R_LED_3V3", "1k", "Resistor_SMD:R_0603_1608Metric", 509.00, 42.00))
elements.append(make_symbol("Device:LED", "LED_3V3", "Blue", "LED_SMD:LED_0603_1608Metric", 509.00, 52.00))
elements.append(make_wire(509.00, 34.29, 509.00, 38.19)) # +3V3 to R_LED pin 1
elements.append(make_wire(509.00, 45.81, 509.00, 48.19)) # R_LED pin 2 to LED Anode
elements.append(make_global_label("GND", "passive", 509.00, 55.81, rot=270)) # LED Cathode to GND

# 9. Feed Vision Rail: FB_VIS (Device:L, 600R/2A) between +3V3 and +3V3_VIS
elements.append(make_symbol("Device:L", "FB_VIS", "FB_600R_2A", "Inductor_SMD:L_0805_2012Metric", 518.00, 34.29, rot=90))
elements.append(make_wire(509.00, 34.29, 514.19, 34.29)) # +3V3 bus to FB_VIS pin 1
elements.append(make_wire(521.81, 34.29, 526.00, 34.29)) # FB_VIS pin 2 to +3V3_VIS
elements.append(make_global_label("+3V3_VIS", "output", 526.00, 34.29, rot=0))


# ==========================================
# SECTION 1 & 9: USB MULTIPLEXER & 3-WAY SWITCH
# U_USB_SW (FSUSB42MUX) at (55.88, 54.61)
# SW_USB_MODE (SW_SP3T) at (55.88, 70.00)
# ==========================================

# 1. U_USB_SW VCC (pin 1 at 55.88, 44.45) and bypass cap C_USB_SW (0.1uF 0603)
elements.append(make_symbol("Device:C", "C_USB_SW", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 65.00, 44.45))
elements.append(make_wire(55.88, 44.45, 65.00, 40.64))
elements.append(make_global_label("+3V3", "input", 55.88, 40.00, rot=90))
elements.append(make_wire(55.88, 44.45, 55.88, 40.00))
elements.append(make_global_label("GND", "passive", 65.00, 48.26, rot=270))

# 2. U_USB_SW GND (pin 5 at 55.88, 64.77)
elements.append(make_global_label("GND", "power_out", 55.88, 64.77, rot=270))

# 3. U_USB_SW Common D+, D- (pins 3, 4 at 45.72, 49.53 and 45.72, 52.07)
elements.append(make_global_label("USB_D+", "bidirectional", 45.72, 49.53, rot=180))
elements.append(make_global_label("USB_D-", "bidirectional", 45.72, 52.07, rot=180))

# Wire J1 D+, D- to USB_D+, USB_D-
# J1 D+ pin A6/B6 at (48.26, 57.15) and D- pin A7/B7 at (48.26, 52.07)
elements.append(make_global_label("USB_D-", "bidirectional", 48.26, 52.07, rot=0))
elements.append(make_wire(48.26, 57.15, 48.26, 59.69))
elements.append(make_global_label("USB_D+", "bidirectional", 48.26, 59.69, rot=0))

# 4. U_USB_SW HSD1+ (pin 7 at 66.04, 57.15), HSD1- (pin 6 at 66.04, 59.69) -> MAIN ESP32
elements.append(make_global_label("MAIN_USB_D+", "bidirectional", 66.04, 57.15, rot=0))
elements.append(make_global_label("MAIN_USB_D-", "bidirectional", 66.04, 59.69, rot=0))

# 5. U_USB_SW HSD2+ (pin 9 at 66.04, 49.53), HSD2- (pin 8 at 66.04, 52.07) -> VISION ESP32
elements.append(make_global_label("VIS_USB_D+", "bidirectional", 66.04, 49.53, rot=0))
elements.append(make_global_label("VIS_USB_D-", "bidirectional", 66.04, 52.07, rot=0))

# 6. U_USB_SW SEL (pin 2 at 45.72, 59.69) and ~OE (pin 10 at 45.72, 57.15)
elements.append(make_symbol("Device:R", "R_OE_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 36.00, 60.00))
elements.append(make_symbol("Device:R", "R_SEL_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 42.00, 65.00))

# ~OE pin 10 to R_OE_PD pin 1 (36, 56.19) and label USB_SW_OE
elements.append(make_wire(45.72, 57.15, 36.00, 57.15))
elements.append(make_wire(36.00, 57.15, 36.00, 56.19))
elements.append(make_label("USB_SW_OE", 36.00, 57.15, rot=180))
elements.append(make_global_label("GND", "passive", 36.00, 63.81, rot=270)) # R_OE_PD pin 2 to GND

# SEL pin 2 to R_SEL_PD pin 1 (42, 61.19) and label USB_SW_SEL
elements.append(make_wire(45.72, 59.69, 42.00, 59.69))
elements.append(make_wire(42.00, 59.69, 42.00, 61.19))
elements.append(make_label("USB_SW_SEL", 42.00, 59.69, rot=180))
elements.append(make_global_label("GND", "passive", 42.00, 68.81, rot=270)) # R_SEL_PD pin 2 to GND

# 7. SW_USB_MODE (SW_SP3T) at (55.88, 70.00)
# Pin 3 (Common) at (50.80, 69.85) -> +3V3
elements.append(make_wire(50.80, 69.85, 46.00, 69.85))
elements.append(make_global_label("+3V3", "input", 46.00, 69.85, rot=180))

# Pin 1 (Pos 1: MAIN) at (60.96, 67.31) -> USB_SW_SEL
elements.append(make_label("USB_SW_SEL", 60.96, 67.31, rot=0))

# Pin 2 (Pos 2: CHG ONLY) at (60.96, 69.85) -> USB_SW_OE
elements.append(make_label("USB_SW_OE", 60.96, 69.85, rot=0))

# Pin 4 (Pos 3: VISION) at (60.96, 72.39) -> No connect (SEL=0, OE=0 via pulldowns)
elements.append(make_no_connect(60.96, 72.39))


# ==========================================
# POWER FLAGS (To clear ERC power_pin_not_driven)
# ==========================================
flags = [
    ("GND", 25.00, 20.00, "#FLG101"),
    ("VBUS", 35.00, 20.00, "#FLG102"),
    ("+3V3", 45.00, 20.00, "#FLG103"),
    ("V_SERVO", 55.00, 20.00, "#FLG104"),
    ("VBAT_SW", 65.00, 20.00, "#FLG105")
]

for net, x, y, flg_ref in flags:
    elements.append(make_symbol("power:PWR_FLAG", flg_ref, "PWR_FLAG", "", x, y, rot=0))
    elements.append(make_global_label(net, "power_out", x, y, rot=0))

# Join all new elements and inject right before the sheet_instances block
injection = "".join(elements)
sheet_instances_idx = content.rfind("(sheet_instances")
if sheet_instances_idx == -1:
    sheet_instances_idx = len(content) - 2

new_content = content[:sheet_instances_idx] + injection + content[sheet_instances_idx:]

with open(sch_path, 'w', encoding='utf-8') as f:
    f.write(new_content)

print("Successfully injected all subsystem wiring, components, and PWR_FLAGs!")
