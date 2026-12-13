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
if sys.argv[1]=="s2":
    import cv2
    def sc(f): z=np.load(f); return z["g"],float(z["ox"]),float(z["oy"]),float(z["res"])
    f,ax=plt.subplots(2,1,figsize=(15,17)); 
    for x,r,t in ((ax[0],"off1","고치기 전 (off1): 가짜 벽에 갇혀 시간 초과, x -19.5 까지 나감"),(ax[1],"S2_run1","고친 뒤 (S2_run1): 178초 완료, 범위 안")):
        g,ox,oy,s=sc(L+r+"/mapper.npz"); im=np.full(g.shape+(3,),.7); im[g==0]=1; im[(g>0)&(g<90)]=(.95,.8,.5); im[g>=90]=.1; x.imshow(im,origin="lower",extent=(ox,ox+g.shape[1]*s,oy,oy+g.shape[0]*s),interpolation="nearest"); T=trace(L+r); x.plot(T[:,1],T[:,2],color=BL,lw=1.8); x.plot([-11.5,9,9,-11.5,-11.5],[-2.2,-2.2,9.5,9.5,-2.2],color=OR,ls="--",lw=2); x.set_xlim(-20,11); x.set_ylim(-5,11); x.grid(False); x.set_title(t); x.set_ylabel("y [m]")
    ax[1].set_xlabel("x [m]   (파랑 = robot1 경로, 주황 점선 = 탐색 범위, 노랑 = 낮은 잔해)"); out("S2_map_before_after.png")
    f,ax=plt.subplots(1,2,figsize=(17,7)); sh=["0 (정확)","+0.02","-0.02","-0.04","-0.06","-0.10"]; v=[5418,8944,6974,8523,10024,12464]; b=ax[0].bar(sh,v,color=[BL]+[GR]*5); ax[0].bar_label(b); ax[0].set_title("깊이 사진과 위치의 시각 차이에 따른 높은 장애물 칸 수\n(같은 기록 shadow3 을 다시 쌓음)",fontsize=13); ax[0].set_xlabel("시각 차이 [초]"); ax[0].grid(axis="x",visible=False)
    n=["run8\n(지난밤)","shadow2","on1","off1","off2","S1_off","S1_on","S2_run1\n(고친 뒤)"]; v=[11751,14592,16619,18897,17078,10508,11456,6223]; b=ax[1].bar(n,v,color=[GR]*7+[BL]); ax[1].bar_label(b,fontsize=12); ax[1].tick_params(axis="x",labelsize=11); ax[1].set_title("전체 주행이 끝났을 때 깊이 장애물 칸 수 (같은 배치)",fontsize=13); ax[1].grid(axis="x",visible=False); out("S2_depth_time_shift.png")
