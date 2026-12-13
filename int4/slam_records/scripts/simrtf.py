# simrtf.py <run...> : sim.log 의 5초별 RTF. 임무 중 (로봇이 움직이기 시작한 뒤) 평균
import sys,re,os
for r in sys.argv[1:]:
    V=[(float(a),float(b)) for a,b in re.findall(r"\[SIM\] t=(\d+) RTF=([\d.]+)",open(os.path.expanduser(f"~/ares_logs/int4slam/{r}/sim.log"),errors="ignore").read())]; go=[v for t,v in V if t>45]; print(r,"%.2f (최저 %.2f, %d개)"%(sum(go)/len(go),min(go),len(go)))
