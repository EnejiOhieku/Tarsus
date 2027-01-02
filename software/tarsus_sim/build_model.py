#!/usr/bin/env python3
"""Build tarsus.xml (MuJoCo) from the URDF, adding what a URDF cannot hold: floor, servos, sensors, poses.

usage: python3 build_model.py        (after changing the URDF)
"""
import math, pathlib, re
import mujoco

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent / 'tarsus_ros/src/tarsus_description'
LEGS = ['rf', 'rm', 'rr', 'lf', 'lm', 'lr']
SEGMENTS = ['coxa', 'femur', 'tibia']
SERVO = {'coxa': 0.201, 'femur': 0.325, 'tibia': 0.201}  # stall torque at 5.54 V, N.m (same as the URDF effort limits)
FULL_TORQUE_ERROR = math.radians(3)  # ASSUMED position error at which a servo reaches stall torque
ROTOR_INERTIA = 1e-4                 # ASSUMED kg.m2 at the output shaft (motor inertia through the gear train)
FOOT_FRICTION = 0.8                  # ASSUMED TPU on a hard floor
CAMERA_DIAGONAL_FOV = math.radians(120)     # OV2640 module; ASSUMED to be the diagonal, with a distortion-free lens
CAMERA_SIZE = (1600, 1200)
DEPTH_FOV, DEPTH_SIZE = 60, (121, 100)      # A010: 60 deg high, 70 wide (Sipeed). Taken as undistorted and upright; 121 columns are then squeezed to 100
LIGHT_ANGLE = 65                     # deg from the axis; ASSUMED for a bare 120 deg LED
LIGHT, LIGHT_FALL = .29, [.05, 1, 0] # ASSUMED: about 50 lm beside a room of 300 lux, as bright as it looks to the eye
STAND = math.radians(35)             # femur up 35 deg, shin vertical


def build():
    urdf = (PKG / 'urdf/tarsus.urdf').read_text()
    # MuJoCo welds the root link to the world, so give it an explicit floating joint
    head = ('<mujoco><compiler discardvisual="false" fusestatic="false" strippath="true" balanceinertia="false"/></mujoco>'
            '<link name="world"/><joint name="root" type="floating"><parent link="world"/><child link="base_link"/></joint>')
    urdf = re.sub(r'(<robot[^>]*>)', lambda m: m[1] + head, urdf, count=1)
    assets = {p.name: p.read_bytes() for p in (PKG / 'meshes/visual').glob('*.stl')}
    s = mujoco.MjSpec.from_string(urdf, assets=assets)
    s.modelname = 'tarsus'
    s.meshdir = str(pathlib.Path('../tarsus_ros/src/tarsus_description/meshes/visual'))
    o = s.option
    o.timestep, o.integrator, o.cone = 0.001, mujoco.mjtIntegrator.mjINT_IMPLICITFAST, mujoco.mjtCone.mjCONE_ELLIPTIC
    o.impratio = 10     # less foot creep
    o.noslip_iterations = 1     # none at all: on uneven ground a resting robot turned 1.7 degrees a minute, and took that for its gyro's error

    for g in s.geoms:
        if g.type == mujoco.mjtGeom.mjGEOM_MESH: g.contype = g.conaffinity = 0; g.group = 2; g.mass = 0
        else: g.group = 3
        if g.meshname == 'base_link_lid': g.group = 1        # press 1 in the viewer to see the main board
        if g.meshname in ('base_link', 'base_link_upper_body'): g.group = 0      # body shell: press 0 to see the battery and servos
    s.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                  rgb1=[.74, .77, .82], rgb2=[.68, .71, .77], width=256, height=256)
    grid = s.add_material(name='grid', texrepeat=[10, 10], texuniform=True); grid.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'grid'   # 5 cm squares
    s.worldbody.add_geom(name='floor', material='grid', group=2, type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.05],
                         friction=[FOOT_FRICTION, 0.005, 0.0001])
    s.worldbody.add_light(pos=[0.3, 0.5, 1.5], dir=[-0.2, -0.3, -1], diffuse=[.45, .45, .45], specular=[.1, .1, .1])
    # soft, even light and a pale sky, so the CAD colours read as they do in SolidCraft
    s.visual.headlight.ambient, s.visual.headlight.diffuse, s.visual.headlight.specular = [.45] * 3, [.45] * 3, [.05] * 3
    s.add_texture(name='sky', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                  rgb1=[.94, .96, .98], rgb2=[.80, .83, .88], width=256, height=1536)
    for j in s.joints:
        if j.type == mujoco.mjtJoint.mjJNT_HINGE: j.armature = ROTOR_INERTIA

    for leg in LEGS:
        for seg in SEGMENTS:
            j, stall = s.joint(f'joint_{seg}_{leg}'), SERVO[seg]
            a = s.add_actuator(name=f'{seg}_{leg}', target=j.name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.set_to_position(kp=round(stall / FULL_TORQUE_ERROR, 3))
            a.ctrllimited = a.forcelimited = True
            a.ctrlrange, a.forcerange = j.range, [-stall, stall]
        foot = s.body(f'foot_{leg}')
        for g in foot.geoms:
            if g.type == mujoco.mjtGeom.mjGEOM_SPHERE:
                g.name = f'foot_{leg}'; g.friction = [FOOT_FRICTION, 0.005, 0.0001]
        # the FSR: normal force pressed on the cap
        site = foot.add_site(name=f'fsr_{leg}', pos=[0, 0, 0.0035], size=[0.009, 0, 0], group=4)
        s.add_sensor(name=f'fsr_{leg}', type=mujoco.mjtSensor.mjSENS_TOUCH, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)
    s.body('imu_link').add_site(name='imu')
    # the OV2640, 2 mm in front of the camera plate (its glass); MuJoCo cameras look along -z, optical frames along +z
    fovy = 2 * math.atan(math.tan(CAMERA_DIAGONAL_FOV / 2) * CAMERA_SIZE[1] / math.hypot(*CAMERA_SIZE))
    s.body('camera_optical_frame').add_camera(name='ov2640', pos=[0, 0, 0.002], quat=[0, 1, 0, 0], fovy=math.degrees(fovy), resolution=CAMERA_SIZE)
    s.body('depth_optical_frame').add_camera(name='a010', pos=[0, 0, 0.001], quat=[0, 1, 0, 0], fovy=DEPTH_FOV, resolution=DEPTH_SIZE)
    # the camera light, off until the vision firmware's code turns it on. MuJoCo lights look along dir
    s.body('light_link').add_light(name='camera_light', type=mujoco.mjtLightType.mjLIGHT_SPOT, pos=[.001, 0, 0], dir=[1, 0, 0], cutoff=LIGHT_ANGLE, exponent=1, active=False,
                                   ambient=[0, 0, 0], diffuse=[LIGHT, LIGHT, .95 * LIGHT], specular=[.05, .05, .05], castshadow=False, attenuation=LIGHT_FALL)
    for n, t in (('accel', mujoco.mjtSensor.mjSENS_ACCELEROMETER), ('gyro', mujoco.mjtSensor.mjSENS_GYRO)):
        s.add_sensor(name=n, type=t, objtype=mujoco.mjtObj.mjOBJ_SITE, objname='imu')

    # stand: shin vertical, so the hip pivot is 80 - 55 sin(femur) mm up and the body frame 18.1 mm above that
    pose = [0, STAND, -STAND] * 6
    names = [j.name for j in s.joints if j.type == mujoco.mjtJoint.mjJNT_HINGE]
    assert names == [f'joint_{seg}_{leg}' for leg in LEGS for seg in SEGMENTS], names
    s.add_key(name='stand', qpos=[0, 0, 0.0981 - 0.055 * math.sin(STAND), 1, 0, 0, 0] + pose, ctrl=pose)
    return s, s.compile()


if __name__ == '__main__':
    s, m = build()
    (HERE / 'tarsus.xml').write_text('<!-- GENERATED by build_model.py from tarsus.urdf. Do not edit. -->\n' + s.to_xml())
    m = mujoco.MjModel.from_xml_path(str(HERE / 'tarsus.xml'))   # prove the written file loads on its own
    print(f'tarsus.xml: {m.body_subtreemass[0] * 1e3:.0f} g, {m.nu} servos, {m.nsensor} sensors, {m.ngeom} geoms')
