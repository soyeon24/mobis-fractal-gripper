# 2027 MOBIS Robotics Challenge - fractal tendon gripper

Hyundai Mobis gripper competition (2027 MOBIS Robotics Challenge) preliminary-round work. The application deadline is 2026-12-04.

The design is a 4-finger tendon-driven hand (3 fingers + opposable thumb, 11 joints). A whiffletree splits one pull between the fingers, and a fractal (whiffletree-style) rocker pad sits in the palm. The pad's rocker arc centers lie on the contact faces, so the contact force spreads evenly over 4 points on curved or tilted surfaces.

| Folder | Contents |
|---|---|
| `hyundai_gripper/진행상황.md` | Application status and finished answer drafts (Korean), design decisions |
| `hyundai_gripper/sim/` | MuJoCo pad simulations and results (`RESULTS.md`) |
| `hyundai_gripper/report/` | Pad reset-mechanism report |
| `hyundai_gripper/papers.md` | Literature notes |
| `gripper/cad/` | Cardboard (delivery-box) build: parametric CAD in plain Python, A3 drawings, 1:1 A4 cutting templates, DXF, STL, renders |
| `gripper/archive/` | Competition info, form fields, judges, design decision log |
| `gripper/*.py`, `gripper/models/`, `gripper/results/`, `gripper/figures/` | MuJoCo hand experiments |

Regenerate the cardboard drawings (needs only numpy and matplotlib):

```
cd gripper/cad
python drawings_box.py
python templates_box.py
```
