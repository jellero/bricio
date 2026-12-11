"""Build web/index.html: the full viewer page in ONE self-contained file (model and report embedded).
Opens with a double click (file://) and works on GitHub Pages. Run after bricio6_cad.py + glb2json.py.
Usage: python mkweb.py [out6] [web/index.html]"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1] if len(sys.argv) > 1 else 'out6'
DST = sys.argv[2] if len(sys.argv) > 2 else os.path.join('web', 'index.html')
src = open(os.path.join(HERE, SRC, 'index.html'), encoding='utf-8').read()
old = ("Promise.all([fetch('report.json').then(r=>r.json()),new Promise((res,rej)=>ld.load('bricio.gltf.json',res,"
       "x=>{if(x.loaded)$('#load').textContent='Caricamento modello… '+(x.loaded/1048576).toFixed(1)+' MB'},rej))]).then(([rep,g])=>{")
new = ("new Promise(r=>document.readyState==='loading'?document.addEventListener('DOMContentLoaded',r):r())"
       ".then(()=>new Promise((res,rej)=>setTimeout(()=>{try{const rep=JSON.parse($('#data-report').textContent);"
       "ld.parse($('#data-model').textContent,'',g=>res([rep,g]),rej)}catch(e){rej(e)}},30))).then(([rep,g])=>{")
assert src.count(old) == 1
page = src.replace(old, new)
emb = lambda t: t.replace('</', '<' + chr(92) + '/')          # safe inside <script type="application/json">
rep = open(os.path.join(HERE, SRC, 'report.json'), encoding='utf-8').read()
mdl = open(os.path.join(HERE, SRC, 'bricio.gltf.json'), encoding='utf-8').read()
data = (f'<script type="application/json" id="data-report">{emb(rep)}</script>\n'
        f'<script type="application/json" id="data-model">{emb(mdl)}</script>\n')
i = page.rindex('</body>')
page = page[:i] + data + page[i:]
os.makedirs(os.path.dirname(os.path.join(HERE, DST)), exist_ok=True)
open(os.path.join(HERE, DST), 'w', encoding='utf-8').write(page)
print(round(len(page.encode()) / 1e6, 1), 'MB')
