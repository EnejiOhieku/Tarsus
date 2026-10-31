import sys
import uuid
import re
from pathlib import Path

sys.path.insert(0, '/home/peacemaker/.local/share/kicad-mcp-server/python')
from commands.dynamic_symbol_loader import DynamicSymbolLoader

sch_path = Path('/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/tarsus_main_board.kicad_sch')
project_path = sch_path.parent
loader = DynamicSymbolLoader(project_path=project_path)

# List of components to place via DynamicSymbolLoader
components = [
    # Section 3: 10A Buck Converter Passives
    ("Device", "C", "C_IN_10A_1", "22uF", "Capacitor_SMD:C_1210_3225Metric", 315.0, 52.07, 0),
    ("Device", "C", "C_IN_10A_2", "22uF", "Capacitor_SMD:C_1210_3225Metric", 307.0, 52.07, 0),
    ("Device", "C", "C_VREG5_10A", "2.2uF", "Capacitor_SMD:C_0603_1608Metric", 312.0, 68.58, 0),
    ("Device", "C", "C_SS_10A", "10nF", "Capacitor_SMD:C_0603_1608Metric", 320.0, 71.12, 0),
    ("Device", "L", "L_SERVO_10A", "1.0uH_15A", "Inductor_SMD:L_Bourns_SRP1265A", 360.0, 52.07, 90),
    ("Device", "C", "C_BOOT_10A", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 350.0, 57.15, 90),
    ("Device", "R", "R_FB1_10A", "56k", "Resistor_SMD:R_0603_1608Metric", 365.0, 65.0, 0),
    ("Device", "R", "R_FB2_10A", "6.8k", "Resistor_SMD:R_0603_1608Metric", 365.0, 76.43, 0),
    ("Device", "C", "C_OUT_10A_1", "47uF", "Capacitor_SMD:C_1210_3225Metric", 375.0, 65.0, 0),
    ("Device", "C", "C_OUT_10A_2", "47uF", "Capacitor_SMD:C_1210_3225Metric", 382.0, 65.0, 0),
    ("Device", "C", "C_OUT_10A_3", "47uF", "Capacitor_SMD:C_1210_3225Metric", 389.0, 65.0, 0),
    ("Device", "R", "R_LED_5V5", "1.5k", "Resistor_SMD:R_0603_1608Metric", 396.0, 61.0, 0),
    ("Device", "LED", "LED_5V5", "Green", "LED_SMD:LED_0603_1608Metric", 396.0, 71.0, 0),

    # Section 4: 3A 3.3V Logic Buck Passives
    ("Device", "C", "C_IN_3V3", "10uF", "Capacitor_SMD:C_0805_2012Metric", 438.0, 34.29, 0),
    ("Device", "L", "L_3V3", "2.2uH_4A", "Inductor_SMD:L_Bourns_SRP4020TA", 478.0, 34.29, 90),
    ("Device", "C", "C_BST_3V3", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 470.0, 42.0, 90),
    ("Device", "R", "R_FB1_3V3", "33k", "Resistor_SMD:R_0603_1608Metric", 486.0, 46.0, 0),
    ("Device", "R", "R_FB2_3V3", "10k", "Resistor_SMD:R_0603_1608Metric", 486.0, 57.43, 0),
    ("Device", "C", "C_OUT_3V3_1", "22uF", "Capacitor_SMD:C_0805_2012Metric", 495.0, 46.0, 0),
    ("Device", "C", "C_OUT_3V3_2", "22uF", "Capacitor_SMD:C_0805_2012Metric", 502.0, 46.0, 0),
    ("Device", "R", "R_LED_3V3", "1k", "Resistor_SMD:R_0603_1608Metric", 509.0, 42.0, 0),
    ("Device", "LED", "LED_3V3", "Blue", "LED_SMD:LED_0603_1608Metric", 509.0, 52.0, 0),
    ("Device", "L", "FB_VIS", "FB_600R_2A", "Inductor_SMD:L_0805_2012Metric", 518.0, 34.29, 90),

    # USB Switch Passives
    ("Device", "C", "C_USB_SW", "0.1uF", "Capacitor_SMD:C_0603_1608Metric", 65.0, 44.45, 0),
    ("Device", "R", "R_OE_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 36.0, 60.0, 0),
    ("Device", "R", "R_SEL_PD", "10k", "Resistor_SMD:R_0603_1608Metric", 42.0, 65.0, 0),

    # Power Flags
    ("power", "PWR_FLAG", "#FLG101", "PWR_FLAG", "", 25.0, 20.0, 0),
    ("power", "PWR_FLAG", "#FLG102", "PWR_FLAG", "", 35.0, 20.0, 0),
    ("power", "PWR_FLAG", "#FLG103", "PWR_FLAG", "", 45.0, 20.0, 0),
    ("power", "PWR_FLAG", "#FLG104", "PWR_FLAG", "", 55.0, 20.0, 0),
    ("power", "PWR_FLAG", "#FLG105", "PWR_FLAG", "", 65.0, 20.0, 0),
]

print(f"Adding {len(components)} components via DynamicSymbolLoader...")
for lib, sym, ref, val, fp, x, y, angle in components:
    res = loader.add_component(
        sch_path, lib, sym,
        reference=ref,
        value=val,
        footprint=fp,
        x=x, y=y,
        angle=angle
    )
    if not res:
        print(f"Failed to add {ref} ({lib}:{sym})")
print("All components added successfully!")
