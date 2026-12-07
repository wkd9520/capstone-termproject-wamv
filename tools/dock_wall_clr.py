"""dock_wall_clr.py — 결과 .mat 들의 RL 도킹 벽 여유 비교 (2026-12-02)
  python tools/dock_wall_clr.py results/TP_vrx_*.mat
  열: Dock 시작 선수각 · 베이 동 · 선체 네 모서리 ↔ 베이 옆벽 (yb ± 4, 북 22.5 넘은 뒤) 최소 여유 [m] · 그 시각 ·
      북 21 지날 때 선수각 · 동 · RL 이 몬 비율 · Dock 시간
"""
import scipy.io as s, numpy as np, sys
print('file                              psi0  bay  minwall  t     psi@x21  y@x21  RL%  Tdock')
for f in sys.argv[1:]:
    d=s.loadmat(f); col=[str(c[0]) for c in d['col'][0]]; D=d['D']
    g=lambda n: D[:,col.index(n)]
    t=g('t'); m=np.round(g('mode')); i=np.where(m==4)[0]
    if not len(i): print(f,'no dock'); continue
    x=g('x_n')[i]; y=g('y_n')[i]; p=g('psi')[i]; yb=g('yb_sel')[i]
    # wall clearance: walls at yb±4 for north>22.5 (hull corners), back wall 29.8
    c=np.cos(p); s_=np.sin(p); best=99; tb=0
    for a in (2.45,-2.45):
        for b in (1.23,-1.23):
            cn=x+a*c-b*s_; ce=y+a*s_+b*c
            dl=np.minimum(ce-(yb-4),(yb+4)-ce); dl=np.where(cn>22.5,dl,99)
            k=np.argmin(dl)
            if dl[k]<best: best=dl[k]; tb=t[i][k]
    j=np.argmax(x>21) if (x>21).any() else 0
    rl=g('rl_active')[i] if 'rl_active' in col else g('rl_ok')[i]
    print('%-32s %5.1f %4.1f %6.2f %6.1f %7.1f %6.2f %4.0f %5.1f'%(f.split('/')[-1][:32],np.degrees(p[0]),yb[0],best,tb,np.degrees(p[j]),y[j],100*np.mean(rl>0.5),t[i][-1]-t[i][0]))
