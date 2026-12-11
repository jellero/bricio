import os,sys
__file__=os.path.join(os.getcwd(),'bricio7_cad.py')
exec(open('v7_head.py',encoding='utf-8').read()+open('v7_body.py',encoding='utf-8').read())
print('st',{k:st[k] for k in ('holes_b','hw','conn')},'CORE',CORE,'TB_SCREW',TB_SCREW,'EL_Z',EL_Z,'TB_Z',TB_Z,'H_FL',H_FL,'yfw',yfw,'SPR_X',SPR_X,'b6800',P['b6800'])
for p in PARTS:
    if any(p['name'].startswith(k) for k in sys.argv[1].split(',')):
        b=p['shape'].BoundingBox(); print(p['name'],[round(v,1) for v in (b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)])
