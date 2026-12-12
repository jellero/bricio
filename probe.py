import os, sys, time
__file__ = os.path.join(os.getcwd(), 'bricio7_cad.py')
src = open('v7_head.py', encoding='utf-8').read() + open('v7_body.py', encoding='utf-8').read()
exec(src)
poses = sys.argv[1].split(',') if len(sys.argv) > 1 else ['riposo']
side = sys.argv[2] if len(sys.argv) > 2 else 'L'
ALLOW = [("horn_shoulder", "servo_shoulder"), ("horn_shoulder", "shoulder_bracket"), ("horn_abd", "servo_abd"), ("horn_abd", "upper_arm"), ("horn_elbow", "servo_elbow"), ("horn_elbow", "forearm"),
         ("horn_wrist", "servo_wrist"), ("horn_wrist", "wrist_block"), ("spring_pin", "horn_shoulder"), ("horn_grip", "finger_a"), ("horn_grip", "servo_grip"), ("roll_horn", "servo_roll"), ("roll_horn", "hand"),
         ("bolt_", "hand"), ("finger_a", "finger_b"), ("ear_", "head_shell"), ("visor", "head_shell")]
def allowed(a, b):
    return any((a.startswith(x) and b.startswith(y)) or (a.startswith(y) and b.startswith(x)) for x, y in ALLOW)
for pn in poses:
    pose = POSES[pn]; t = time.time()
    ps = [(p, sh) for p, sh in posed(pose) if (p['check'] or p['name'].startswith(('bolt_', 'horn_', 'grip_horn', 'roll_horn', 'tilt_pin'))) and (p['name'].endswith('_' + side) or p['group'] == 'base' or p['group'] in ('pan', 'tilt'))]
    ps = [(p, sh) for p, sh in ps if not p['name'].startswith('link_')]
    arm = [(p, sh) for p, sh in ps if p['name'].endswith('_' + side)]
    bbs = {id(p): sh.BoundingBox() for p, sh in ps}
    hits = []
    for (pa, a) in arm:
        for (pb, b) in ps:
            if pa is pb or (pb['name'].endswith('_' + side) and pb['name'] < pa['name']): continue
            if pa['group'] == pb['group'] and pa['group'] != 'base' and pb['name'].endswith('_' + side) and sys.argv[3:4] == ['moving']: continue
            if allowed(pa['name'], pb['name']): continue
            A, B = bbs[id(pa)], bbs[id(pb)]
            if A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin: continue
            v = a.intersect(b).Volume()
            if v > 0.05: hits.append((pa['name'], pb['name'], round(v, 2)))
    print(pn, len(hits), round(time.time() - t), 's')
    for h in hits: print('   ', h)
