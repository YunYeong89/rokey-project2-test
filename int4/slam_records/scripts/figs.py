# figs.py s1 : 단계별 그림. 저장 ~/ares_media/int4night2/
import sys; sys.path.insert(0,"/home/rokey/ares-int4/int4/slam_records/scripts")
from rec_lib import *; import rec_lib
O=os.path.expanduser("~/ares_media/int4night2/"); os.makedirs(O,exist_ok=True)
def perf(r): return list(csv.DictReader(open(L+r+"/perf.csv")))
def trace(d,rb="robot1"): return np.array([(float(q["t"]),float(q["x"]),float(q["y"])) for q in csv.DictReader(open(d+"/trace.csv")) if q["robot"]==rb])
def out(f): plt.tight_layout(); plt.savefig(O+f,dpi=100); plt.close(); print(O+f)
if sys.argv[1]=="s1":
    f,(a,b)=plt.subplots(1,2,figsize=(17,7),gridspec_kw=dict(width_ratios=[1,1.5])); N=["SLAM 끔","SLAM 켬","지난밤 코드"]; be=[.70,.68,.72]; m=lambda r:float(np.mean([float(q["rtf"]) for q in perf(r)])); af=[m(r) for r in ("S1_off","S1_on","S1_old")]; x=np.arange(3)
    a.bar(x-.2,be,.38,color=GR,label="재부팅 전, 웹 화면 찍음 (E09)"); a.bar(x+.2,af,.38,color=BL,label="재부팅 후, 녹화 끔"); [a.text(i+d,v+.01,f"{v:.2f}",ha="center") for d,V in((-.2,be),(.2,af)) for i,v in enumerate(V)]; a.axhline(.75,color=OR,ls="--"); a.text(-.48,.755,"기준 0.75",color=OR,ha="left",fontsize=12); a.set_xticks(x,N); a.set_ylim(0,1.08); a.legend(loc="upper left",fontsize=12); a.set_title("전체 주행 RTF 평균"); a.grid(axis="x",visible=False)
    for r,c,n in (("S1_off",BL,N[0]),("S1_on",OR,N[1]),("S1_old",GR,N[2])): p=perf(r); t0=float(p[0]["sim"]); b.plot([float(q["sim"])-t0 for q in p][2:-2],np.convolve([float(q["rtf"]) for q in p],np.ones(5)/5,"valid"),color=c,lw=2,label=n)
    b.axhline(.75,color=OR,ls="--"); b.set_ylim(.4,1.05); b.legend(); b.set_xlabel("시뮬레이션 시각 [s]"); b.set_title("주행 중 RTF (10초 평균, 재부팅 후)"); out("S1_rtf.png")
