import sys, ast
for l in open(sys.argv[1]):
    if l.startswith('{'):
        r = ast.literal_eval(l)
        print(r['nf'], r['obj'], 'rt', r['reset_torque_mNm'], 'ext', r['extension_tendon'], 'rest', r.get('mcp_rest_deg'), 'close', r.get('t_close_s'), 'stroke', r.get('tendon_stroke_mm'), 'tilt', r.get('rocker_tilt_at_grasp_deg'), 'topen', r.get('t_open_s'), 'treset', r.get('t_reset_s'), 'after', r.get('rocker_tilt_after_reset_deg'), 'ok', r['ok'], 'cyc', r.get('t_cycle_s'), r.get('fail', ''))
    else: print(l.strip())
