import json,struct,base64,sys,os
d=sys.argv[1]; b=open(os.path.join(d,'bricio.glb'),'rb').read()
jl=struct.unpack('<I',b[12:16])[0]; j=json.loads(b[20:20+jl]); o=20+jl; bl=struct.unpack('<I',b[o:o+4])[0]
j['buffers'][0]['uri']='data:application/octet-stream;base64,'+base64.b64encode(b[o+8:o+8+bl]).decode()
open(os.path.join(d,'bricio.gltf.json'),'w').write(json.dumps(j,separators=(',',':')))
print(os.path.getsize(os.path.join(d,'bricio.gltf.json'))/1e6,'MB')
