from pathlib import Path
import csv, statistics as st
root=Path(__file__).resolve().parents[1]/'build/ball'
def read(name,skip=0):
    return [list(map(float,x)) for x in list(csv.reader((root/name).read_text().splitlines()))[skip:]]
grid=read('grid.csv');trace=read('trace.csv');real=read('run5.csv',1)
html='''<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>滚球台架 | 06</title><style>body{background:#0b1422;color:#dceaff;max-width:970px;margin:4vh auto;padding:0 4%;font:16px/1.6 system-ui}svg,table{background:#142236;border-radius:14px;width:100%}text{fill:#9bb6cf;font:14px monospace}td,th{text-align:center;padding:10px}b{color:#55e7c5}small{color:#9bb6cf}</style><b>26H / BENCH 06</b><h1>回中 → +10 mm → 回中</h1><table><tr><th>仿真</th><th>去程误差</th><th>回中误差</th><th>换向</th><th>两段均 ≤ 2 mm</th></tr>'''
for n in (0,1):
    r=[x for x in grid if x[0]==n];a,b,c=[st.mean(x[i] for x in r) for i in (5,6,7)]
    html+=f'<tr><td>第 {5+n} 轮</td><td>{a:.2f} mm</td><td>{b:.2f} mm</td><td>{c:.1f} 次</td><td>{sum(max(x[5:7])<=2 for x in r)} / {len(r)}</td></tr>'
html+='</table><small>每段末 0.5 秒平均绝对误差。扫描起点、静摩擦、水平偏置和视觉延时。摩擦为假设值，非实车标定。</small>'
def chart(title,series):
    out='<h3>'+title+'</h3><svg viewBox="0 0 920 210">'
    for i in range(6):
        x=50+168*i;out+=f'<path stroke="#263b52" d="M{x} 15V180"/><text x="{x-7}" y="199">{i}s</text>'
    for y in (-2,0,5,10):
        z=150-11*y;out+=f'<path stroke="#30465e" d="M50 {z}H890"/><text x="14" y="{z+4}">{y}</text>'
    for data,col in series:
        pts=' '.join(f'{50+t*.168:.1f},{150-11*y:.1f}' for t,y in data)
        out+=f'<polyline fill="none" stroke="{col}" stroke-width="2.4" points="{pts}"/>'
    return out+'</svg>'
target=([(0,0),(1000,0),(1000,10),(3000,10),(3000,0),(5000,0)],'#93a8c4')
if (root/'run6.csv').exists():
    latest=read('run6.csv',1)
    html+=chart('第 6 轮实测 · <b>球位（绿色）</b> 与目标（灰色） · mm',[target,([(x[0],x[4]) for x in latest],'#55e7c5')])
    html+='<small>实测起点不同。第 6 轮从零点起步；第 5 轮从 +5.68 mm 起步。</small>'
html+=chart('第 5 轮实测 · 球位 mm（金色）与目标（灰色）',[target,([(x[0],x[4]) for x in real],'#ffb968')])
html+=chart('同工况仿真 · 第 5 轮（金色） / <b>第 6 轮（绿色）</b> · mm',[target]+[([(x[1],x[3]) for x in trace if x[0]==i],col) for i,col in enumerate(['#ffb968','#55e7c5'])])
html+='<small>示例：初始 +5.7 mm，等效静摩擦轴角 2.5°，水平偏置 0°，延时 40 ms。此图不代表第 6 轮实测。</small>'
(root/'compare6.html').write_text(html,encoding='utf-8')
