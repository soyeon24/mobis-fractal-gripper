import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import fractal_sim as f
OUT = f.OUT
plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
# chart: min grip force (N) to lift
data = {  # from runs (VP=False offset pivot, VP=True pivot on contact face)
 "눕힌 원통\nR40, 1.2kg": (15.6, 25.4, 15.0),
 "직육면체\n1.2kg": (15.6, 16.2, 15.6),
 "기울어진 상자\n25°, 1.2kg": (np.nan, 105.4, 10.0),
 "구\nR35, 0.5kg": (6.5, 11.7, 6.0),
}
labels = list(data); x = np.arange(len(labels)); w = 0.26
fig, ax = plt.subplots(figsize=(8, 4.2))
names = ["평평한 패드", "프랙탈 (축이 패드 안쪽)", "프랙탈 (축이 접촉면 위)"]
cols = ["#9aa0a6", "#e8a33d", "#2f7de1"]
for i in range(3):
    v = [data[l][i] for l in labels]
    bars = ax.bar(x + (i - 1) * w, [0 if np.isnan(t) else t for t in v], w, label=names[i], color=cols[i])
    for b, t in zip(bars, v):
        ax.text(b.get_x() + b.get_width() / 2, (0 if np.isnan(t) else t) + 1.5, "실패" if np.isnan(t) else f"{t:.0f}",
                ha="center", fontsize=9)
ax.set_xticks(x, labels); ax.set_ylabel("들어 올리는 데 필요한 최소 쥐는 힘 (N)")
ax.set_title("MuJoCo: 패드 형태별 최소 파지력 (마찰계수 0.4, 낮을수록 좋음)")
ax.legend(fontsize=9); ax.set_ylim(0, 115)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "min_force.png"), dpi=150)
print("chart ok")
# render a snapshot of the VP fractal holding the tilted box
try:
    f.VP = True
    _, xml = f.build("fractal", "box_tilted")
    m, xml, _ = f.add_pairs(xml, 0.4)
    d = mujoco.MjData(m)
    for i in range(int(1.6 / m.opt.timestep)):
        t = i * m.opt.timestep
        d.ctrl[0] = d.ctrl[1] = 40 * min(1, t / 0.3)
        d.ctrl[2] = 0 if t < 1.0 else 0.04 * min(1, (t - 1.0) / 0.5)
        mujoco.mj_step(m, d)
    r = mujoco.Renderer(m, 480, 640)
    cam = mujoco.MjvCamera(); cam.lookat[:] = [0, 0, 0.07]; cam.distance = 0.32; cam.azimuth = 0; cam.elevation = -5
    r.update_scene(d, cam); img = r.render()
    plt.imsave(os.path.join(OUT, "snapshot_tilted_box.png"), img); print("render ok")
except Exception as e:
    print("render failed:", e)
