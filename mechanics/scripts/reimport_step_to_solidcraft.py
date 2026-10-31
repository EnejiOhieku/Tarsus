import os
import subprocess
import json

CLI_BIN = "/home/peacemaker/.local/bin/solidcraft-cli"
BASE_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics"
STEP_DIR = os.path.join(BASE_DIR, "exports", "step")
SC_DIR = os.path.join(BASE_DIR, "solidcraft")

PARTS = [
    ("chassis_body.step", "chassis_body.sc"),
    ("body_cover.step", "body_cover.sc"),
    ("hip_link.step", "hip_link.sc"),
    ("femur_link.step", "femur_link.sc"),
    ("tibia_link.step", "tibia_link.sc")
]

print("Importing clean STEP files into SolidCraft...")
for step_name, sc_name in PARTS:
    step_path = os.path.join(STEP_DIR, step_name)
    sc_path = os.path.join(SC_DIR, sc_name)
    
    cmd = [
        CLI_BIN, "run",
        "--in", step_path,
        "--save", sc_path
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode == 0:
        sz = os.path.getsize(sc_path) / 1024
        print(f"  [OK] {step_name} -> {sc_name} ({sz:.1f} KB)")
    else:
        print(f"  [!] Error importing {step_name}: {res.stderr}")

print("Done re-importing parts.")
