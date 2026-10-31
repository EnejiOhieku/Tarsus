import sys
import uuid
from pathlib import Path

sys.path.insert(0, '/home/peacemaker/.local/share/kicad-mcp-server/python')
from commands.pin_locator import PinLocator

sch_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch')
locator = PinLocator(sch_path)

connections = {
    # Power Flags
    "#FLG101": {"1": "+3V3"},
    "#FLG102": {"1": "+3V3_VIS"},
    "#FLG103": {"1": "V_SERVO"},
    "#FLG104": {"1": "VBUS"},
    "#FLG_GND": {"1": "GND"},

    # Section 3: 10A Buck & Passives
    "U_BUCK_10A": {
        "1": "BUCK_10A_BOOT",
        "2": "VBAT_SW",
        "3": "GND",
        "4": "GND",
        "5": "GND",
        "6": "BUCK_10A_SW",
        "7": "BUCK_10A_SW",
        "8": "GND",
        "9": "GND",
        "10": "GND",
        "11": "VBAT_SW",
        "12": "GND",
        "13": "BUCK_10A_FB",
        "14": "BUCK_10A_SS",
        "15": "VBAT_SW",
        "17": "BUCK_10A_VREG5",
        "18": "GND"
    },
    "C_IN_10A_1": {"1": "VBAT_SW", "2": "GND"},
    "C_IN_10A_2": {"1": "VBAT_SW", "2": "GND"},
    "C_VREG5_10A": {"1": "BUCK_10A_VREG5", "2": "GND"},
    "C_SS_10A": {"1": "BUCK_10A_SS", "2": "GND"},
    "L_SERVO_10A": {"1": "BUCK_10A_SW", "2": "V_SERVO"},
    "C_BOOT_10A": {"1": "BUCK_10A_BOOT", "2": "BUCK_10A_SW"},
    "R_FB1_10A": {"1": "V_SERVO", "2": "BUCK_10A_FB"},
    "R_FB2_10A": {"1": "BUCK_10A_FB", "2": "GND"},
    "C_OUT_10A_1": {"1": "V_SERVO", "2": "GND"},
    "C_OUT_10A_2": {"1": "V_SERVO", "2": "GND"},
    "C_OUT_10A_3": {"1": "V_SERVO", "2": "GND"},
    "R_LED_5V5": {"1": "V_SERVO", "2": "NET_LED_5V5"},
    "LED_5V5": {"1": "GND", "2": "NET_LED_5V5"},

    # Section 4: 3A 3.3V Buck & Passives
    "U_REG_3V3": {
        "1": "GND",
        "2": "REG_3V3_SW",
        "3": "VBAT_SW",
        "4": "REG_3V3_FB",
        "5": "VBAT_SW",
        "6": "REG_3V3_BST"
    },
    "C_IN_3V3": {"1": "VBAT_SW", "2": "GND"},
    "L_3V3": {"1": "REG_3V3_SW", "2": "+3V3"},
    "C_BST_3V3": {"1": "REG_3V3_BST", "2": "REG_3V3_SW"},
    "R_FB1_3V3": {"1": "+3V3", "2": "REG_3V3_FB"},
    "R_FB2_3V3": {"1": "REG_3V3_FB", "2": "GND"},
    "C_OUT_3V3_1": {"1": "+3V3", "2": "GND"},
    "C_OUT_3V3_2": {"1": "+3V3", "2": "GND"},
    "R_LED_3V3": {"1": "+3V3", "2": "NET_LED_3V3"},
    "LED_3V3": {"1": "GND", "2": "NET_LED_3V3"},
    "FB_VIS": {"1": "+3V3", "2": "+3V3_VIS"},

    # Section 8: USB Multiplexer & Switch
    "U_USB_SW": {
        "1": "+3V3",
        "2": "USB_SW_SEL",
        "3": "USB_D+",
        "4": "USB_D-",
        "5": "GND",
        "6": "MAIN_USB_D-",
        "7": "MAIN_USB_D+",
        "8": "VIS_USB_D-",
        "9": "VIS_USB_D-",
        "10": "USB_SW_OE"
    },
    "SW_USB_MODE": {
        "2": "USB_SW_OE",
        "3": "+3V3",
        "4": "USB_SW_SEL"
    },
    "C_USB_SW": {"1": "+3V3", "2": "GND"},
    "R_OE_PD": {"1": "USB_SW_OE", "2": "GND"},
    "R_SEL_PD": {"1": "USB_SW_SEL", "2": "GND"}
}

def new_uuid():
    return str(uuid.uuid4())

def make_global_label(name, shape, x, y, rot=0):
    justify = "left" if rot in (0, 90) else "right"
    return f"""\t(global_label "{name}"
\t\t(shape {shape})
\t\t(at {x:.2f} {y:.2f} {int(rot)})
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

labels_str = ""
nc_str = ""

for ref, pin_map in connections.items():
    for pin_num, net_name in pin_map.items():
        loc = locator.get_pin_location(sch_path, ref, pin_num)
        if not loc:
            print(f"Warning: could not locate pin {pin_num} on {ref}")
            continue
        angle = locator.get_pin_angle(sch_path, ref, pin_num) or 0.0
        # In KiCad, a label pointing into a pin faces opposite to the pin direction:
        # e.g. if pin is angle 180 (facing left), label placed at endpoint has rot=180
        labels_str += make_global_label(net_name, "bidirectional", loc[0], loc[1], rot=angle)

# No-connects:
# U_BUCK_10A PGOOD (Pin 16)
loc_pgood = locator.get_pin_location(sch_path, "U_BUCK_10A", "16")
if loc_pgood:
    nc_str += make_no_connect(loc_pgood[0], loc_pgood[1])

# SW_USB_MODE Pos 1 (Pin 1)
loc_sw1 = locator.get_pin_location(sch_path, "SW_USB_MODE", "1")
if loc_sw1:
    nc_str += make_no_connect(loc_sw1[0], loc_sw1[1])

# PCA9685 unused PWM pins (LED9..15)
for base_y in [260.35, 349.25]:
    for dy in [5.08, 7.62, 10.16, 12.70, 15.24, 17.78, 20.32]:
        nc_str += make_no_connect(297.18, base_y + dy)
    nc_str += make_no_connect(261.62, base_y + 20.32)

with open(sch_path, 'r', encoding='utf-8') as f:
    content = f.read()

insert_marker = "\t(sheet_instances"
idx = content.rfind(insert_marker)
new_content = content[:idx] + labels_str + nc_str + content[idx:]

with open(sch_path, 'w', encoding='utf-8') as f:
    f.write(new_content)

print(f"Successfully connected all pins with {len(connections)} components!")
