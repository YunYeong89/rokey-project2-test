import re,sys,math,csv
sys.path.insert(0,'int4/tools'); sys.path.insert(0,'int4')
from pathlib import Path
from scenario import scenario
src=open('int4/tools/summary.py').read(); ns={}; exec(src[:src.index('print("| 주행')],ns)
R=Path.home()/'ares_logs/int4slam'
def run(pre,seeds):
    good=[];bad=[]
    for s in seeds:
        G=[ns['body'](p) for p in scenario(s)[0].split(';')]; d=R/f'{pre}{s}'
        for x,y,c in re.findall(r"후보 \d+ \((-?[\d.]+), (-?[\d.]+)\) 신뢰도 ([\d.]+)",(d/'bridge.log').read_text(errors='ignore')):
            q=(float(x),float(y)); e=min(ns['dist'](g,q) for g in G); (good if e<1.2 else bad).append((float(c),s,q,[i for i,g in enumerate(G) if ns['dist'](g,q)<1.2]))
    print(pre,seeds,'맞음',len(good),'벗어남',len(bad))
    for th in (.35,.5,.55,.6,.65): print(th,'맞음',sum(g[0]>=th for g in good),'벗어남',sum(b[0]>=th for b in bad))
    print('0.6 아래 맞음',[g for g in good if g[0]<.6]); print('벗어남',sorted(bad))
def stuck(s,pre='S15c_seed'):
    T0=list(csv.DictReader(open(R/f'{pre}{s}'/'trace.csv')))
    for rb in('robot1','robot2'):
        T=[r for r in T0 if r['robot']==rb];k=0;h=False;o=[]
        for j,r in enumerate(T):
            while float(r['t'])-float(T[k]['t'])>10:k+=1
            if float(r['t'])<12: continue
            S=T[k:j+1:10]; st=max(math.hypot(float(q['x'])-float(r['x']),float(q['y'])-float(r['y'])) for q in S)<.3 and sum(abs(float(q['cmd_vx']))+abs(float(q['cmd_vy']))+abs(float(q['cmd_wz']))>.1 for q in S)>.7*len(S)
            if st and not h:o.append((round(float(r['t'])),round(float(r['x']),1),round(float(r['y']),1)))
            h=st
        print(s,rb,len(o),o)
if __name__=='__main__':
    n=int(sys.argv[1]); run('S15_seed',range(1,11)); run('S15c_seed',range(11,n+1))
    for s in range(11,n+1): stuck(s)
