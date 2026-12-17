"""Render the latest Tarsus assembly in several configurations.

Reads solidcraft/tarsus_hex60_v2.sc, drives the 18 revolute joints into each
pose and writes shaded snapshots to exports/renders/. The design file is never
modified: colours, poses and the hidden cover live only in the snapshot script.

    python3 mechanics/scripts/render_configs.py            # every shot
    python3 mechanics/scripts/render_configs.py tall reach # only these

Joint signs (all six legs): coxa + is counter-clockwise seen from above,
femur + pushes the foot down, tibia - kicks the foot outwards and up.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

MECH = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DESIGN = os.path.join(MECH, "solidcraft", "tarsus_hex60_v2.sc")
OUT = os.path.join(MECH, "exports", "renders")
CLI = shutil.which("solidcraft-cli") or os.path.expanduser("~/.local/bin/solidcraft-cli")

LEGS = ("rf", "rm", "rr", "lf", "lm", "lr")
COVER_PATH = [5]      # occurrence id of body_cover:1
HERO = {"target": [0, 0, 42], "yaw": -0.9, "pitch": 0.45, "distance": 430}


def every(coxa, femur, tibia):
    return {leg: (coxa, femur, tibia) for leg in LEGS}


def tripod():
    """rf, rr, lm swing towards -Y while rm, lf, lr stay planted and push back."""
    pose = {}
    for leg in LEGS:
        fwd = -1 if leg[0] == "r" else 1
        pose[leg] = (12 * fwd, -28, 8) if leg in ("rf", "rr", "lm") else (-12 * fwd, 0, 0)
    return pose


HOME = every(0, 0, 0)
REACH = dict(HOME, rf=(-15, -45, -45), lf=(15, -45, -45))

# name: (pose, body lift in mm that puts the feet or belly on Z = 0, view or camera, hide cover)
SHOTS = {
    "home_iso": (HOME, 0, HERO, False),
    "home_side": (HOME, 0, {"target": [0, 0, 42], "yaw": -1.5708, "pitch": 0.03, "distance": 430}, False),
    "home_top": (HOME, 0, {"target": [0, 0, 42], "yaw": -1.5708, "pitch": 1.5, "distance": 470}, False),
    "tall": (every(0, 40, -18), 33.5, dict(HERO, target=[0, 0, 60]), False),
    "crouch": (every(0, -30, 25), -14.9, HERO, False),
    "stowed": (every(0, -58, 28), -24, HERO, False),
    "tripod_gait": (tripod(), 0, HERO, False),
    "reach": (REACH, 0, HERO, False),
    "cover_off": (HOME, 0, {"target": [0, 0, 42], "yaw": -0.9, "pitch": 0.75, "distance": 330}, True),
    "leg_closeup": (HOME, 0, {"target": [105, 0, 45], "yaw": -1.1, "pitch": 0.3, "distance": 190}, False),
}


def colours():
    def paint(parts, colour):
        return {"command": "appearance.assign", "params": {"components": parts, "color": colour}}

    def per_leg(*parts):
        return [f"{p}_{leg}" for p in parts for leg in LEGS]

    return [
        paint(["body_cover"] + per_leg("femur"), "#e8752a"),
        paint(["chassis_body"], "#4a5568"),
        paint(per_leg("hip", "tibia"), "#d9dee5"),
        paint(per_leg("servo_coxa", "servo_femur", "servo_tibia"), "#2f7fd0"),
        paint(per_leg("horn_coxa", "horn_femur", "horn_tibia"), "#ffffff"),
        paint(per_leg("foot_cap"), "#2b2f36"),
    ]


def script(pose, lift, hide_cover):
    cmds = colours()
    if lift:
        cmds.append({"command": "occurrence.move", "params": {
            "occurrence": "chassis_body:1", "space": "world",
            "translate": [0, 0, lift], "move_grounded": True}})
        cmds.append({"command": "joint.solve", "params": {}})
    for leg, angles in pose.items():
        for joint, value in zip(("coxa", "femur", "tibia"), angles):
            if value:
                cmds.append({"command": "joint.drive", "params": {
                    "joint": f"joint_{joint}_{leg}", "value": value, "quiet": True}})
    if hide_cover:
        cmds.append({"command": "browser.visibility", "params": {
            "visible": False, "paths": [COVER_PATH]}})
    return {"commands": cmds}


def main(names):
    unknown = [n for n in names if n not in SHOTS]
    if unknown:
        sys.exit(f"unknown shot(s): {', '.join(unknown)}; choose from {', '.join(SHOTS)}")
    os.makedirs(OUT, exist_ok=True)
    for name in names or SHOTS:
        pose, lift, camera, hide_cover = SHOTS[name]
        out = os.path.join(OUT, f"tarsus_{name}.png")
        with tempfile.NamedTemporaryFile("w", suffix=".json") as f:
            json.dump(script(pose, lift, hide_cover), f)
            f.flush()
            subprocess.run([CLI, "snapshot", f.name, "--in", DESIGN, "--out", out,
                            "--width", "1600", "--height", "1200", "--no-axes",
                            "--camera", json.dumps(camera)],
                           check=True, stdout=subprocess.DEVNULL)
        print("render:", out, flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
