"""figures for the application (item 1-1): top view of the left-right half-moon pads wrapping a cylinder / a turned box."""
import sys, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
from PIL import Image
import hand as H

def grab(obj, nf, pad, F, name, views):
    xml, g = H.build(nf, pad, obj)
    xml = xml.replace('rgba="0.35 0.37 0.42 1"', 'rgba="0.35 0.37 0.42 0.10"').replace('rgba="0.30 0.32 0.36 1"', 'rgba="0.30 0.32 0.36 0.30"')
    xml = xml.replace('<asset>', '<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="64" height="64"/>')
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]
    aF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "flex"); m.actuator_forcerange[aF] = [0, F]
    aL = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "lift")
    dt = m.opt.timestep; L = 0.0
    for i in range(int(2.4 / dt)):
        t = i * dt
        if t > 0.3: L = min(g["Lmax"], L + H.P["v_t"] * dt)
        d.ctrl[aF] = L
        if t > 1.5: d.ctrl[aL] = min(0.05, 0.1 * (t - 1.5))
        mujoco.mj_step(m, d)
    r = mujoco.Renderer(m, 900, 1200)
    wr = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "wrist")]
    for vn, (az, el, dist, dz) in views.items():
        cam = mujoco.MjvCamera(); cam.lookat[:] = [wr[0], wr[1], wr[2] + dz]; cam.azimuth = az; cam.elevation = el; cam.distance = dist
        r.update_scene(d, camera=cam); Image.fromarray(r.render()).save(os.path.join(H.FIGS, f"{name}_{vn}.png"))
    r.close(); print("saved", name)

V = {"top": (90, -89, 0.30, -0.06), "side": (0, -8, 0.36, -0.05), "iso": (40, -28, 0.40, -0.05)}
grab(H.obj_cyl(0.03, 0.08, 0.3, "cyl"), 2, "fractal", 60.0, "fig_2finger_cylinder", V)
grab(H.obj_box(0.05, 0.05, 0.08, 0.25, "box", yaw=math.radians(20)), 2, "fractal", 60.0, "fig_2finger_box_turned20", V)
grab(H.obj_cyl(0.03, 0.08, 0.3, "cyl"), 3, "fractal", 60.0, "fig_3finger_cylinder", V)
grab(H.obj_sphere(0.03, 0.03, "bulb"), 4, "fractal", 20.0, "fig_4finger_bulb", V)
