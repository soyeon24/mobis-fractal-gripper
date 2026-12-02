import sys, json, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fractal_sim as f
f.VP = True
out = {}
# 1) force window for small battery, joint-limit variants
win = []
for rng in (20, 12, 8):
    f.RANGE = {1: min(15, rng), 2: rng, 3: rng}
    oks = [F for F in (1, 2, 3, 5, 8, 12, 16, 20, 30, 40, 60, 80) if f.run('fractal', 'battery', F)['ok']]
    win.append({'range_deg': rng, 'ok_forces': oks})
    print('battery window', win[-1], flush=True)
f.RANGE = {1: 15, 2: 20, 3: 20}
out['battery_window'] = win
out['battery_flat_ok'] = [F for F in (1, 2, 5, 20, 80, 200) if f.run('flat', 'battery', F)['ok']]
print('flat battery', out['battery_flat_ok'], flush=True)
# 2) stiffness effect with VP (cylinder & tilted box) and reset residual
ke = []
for k in (0.0, 0.02, 0.05, 0.1):
    ke.append({'k': k, 'cyl': f.min_force('fractal', 'cyl_lying', k=k, fl=0.0005),
               'tilted': f.min_force('fractal', 'box_tilted', k=k, fl=0.0005),
               'reset_residual_deg': f.reset_test(k, 0.0005)})
    print('k', ke[-1], flush=True)
out['k_effect_vp'] = ke
# 3) pin loads at 40 N on the 1.2 kg tub (lying) and tilted box, VP
for obj in ('cyl_lying', 'box_tilted', 'box_upright'):
    r = f.run('fractal', obj, 40.0, record=True)
    out['pins40_' + obj] = {'ok': r['ok'], 'pin_load_N': r['pin_load_N'], 'n_geoms': r['n_touching_geoms'],
                            'sum_normal_N': r['sum_normal_N'],
                            'max_tip_normal_N': max(c['normal_N'] for c in r['contacts'])}
    print(obj, out['pins40_' + obj]['ok'], {k: round(v, 1) for k, v in r['pin_load_N'].items() if k.startswith('L')},
          'maxtip', round(out['pins40_' + obj]['max_tip_normal_N'], 1), flush=True)
json.dump(out, open(os.path.join(f.OUT, 'results_vp.json'), 'w'), indent=1)
