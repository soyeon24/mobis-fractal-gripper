import sys, json, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fractal_sim as f
f.VP = True
orig = f.object_xml
res = {'tilt': [], 'radius': []}
def tilted(deg):
    def ox(obj):
        if obj != 'tilt': return orig(obj)
        a = b = 0.035; th = math.radians(deg)
        g = f'<geom name="obj" type="box" size="0.04 {a} {b}" euler="{deg} 0 0" mass="1.2" rgba="0.6 0.6 0.6 1"/>'
        return g, a*math.sin(th)+b*math.cos(th), a*math.cos(th)+b*math.sin(th)
    return ox
for deg in (0, 5, 10, 15, 20, 30, 40):
    f.object_xml = tilted(deg)
    row = {'deg': deg}
    for pad in ('flat', 'fractal'):
        row[pad] = sum(f.run(pad, 'tilt', F)['ok'] for F in (20, 40, 60, 80, 120))  # successes out of 5 forces
    res['tilt'].append(row); print('tilt', row, flush=True)
def cyl(R, mass=1.2):
    def ox(obj):
        if obj != 'cylR': return orig(obj)
        g = f'<geom name="obj" type="cylinder" fromto="-0.04 0 0 0.04 0 0" size="{R}" mass="{mass}" rgba="0.6 0.6 0.6 1"/>'
        return g, R, R
    return ox
for R in (0.015, 0.025, 0.04, 0.06):
    f.object_xml = cyl(R)
    row = {'R_mm': R*1e3, 'flat': f.min_force('flat', 'cylR'), 'fractal': f.min_force('fractal', 'cylR')}
    res['radius'].append(row); print('radius', row, flush=True)
json.dump(res, open(os.path.join(f.OUT, 'results_sweep.json'), 'w'), indent=1)
