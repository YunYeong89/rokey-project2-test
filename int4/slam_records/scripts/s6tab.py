import re,csv,sys,math; sys.path.insert(0,"/home/rokey/ares-int4/int4/tools")
src=open("/home/rokey/ares-int4/int4/tools/summary.py").read(); ns={"math":math}; i=src.index("def body"); exec(src[i:src.index("print(",i)],ns)
PP={"A":"0.0,0.8,90,stand;5.5,3.2,0,side;-4.0,-0.5,90,prone","B":"9.0,-0.8,180,stand;-6.3,-1.8,180,side;1.6,4.2,90,prone"}
for r in sys.argv[1:]:
    q="B" if "_B" in r else "A"; d="/home/rokey/ares_logs/int4slam/"+r; W=[(float(x["wall"]),float(x["t"])) for x in csv.DictReader(open(d+"/trace.csv")) if x["robot"]=="robot1"]; sim=lambda w:min(W,key=lambda z:abs(z[0]-w))[1]
    nav=open(d+"/nav.log",errors="ignore").read(); t0=sim(float(re.search(r"\[(\d+\.\d+)\].*임무 시작",nav)[1]))
    b=open(d+"/bridge.log").read(); pl=open(d+"/people.log").read()
    C=[(sim(float(a))-t0,float(x),float(y),float(c)) for a,x,y,c in re.findall(r"\[(\d+\.\d+)\] \[mission_bridge\]: 후보 \d+ \((-?[\d.]+), (-?[\d.]+)\) 신뢰도 ([\d.]+)",b)]
    S=[(sim(float(a))-t0,float(x),float(y),float(c)) for a,x,y,c in re.findall(r"\[(\d+\.\d+)\] \[go2_hospital_person_mapper\]: \[SURVIVOR CONFIRMED #\d+\] map=\((-?[\d.]+), (-?[\d.]+)\) conf=([\d.]+)",pl)]
    print("==",r)
    for p in PP[q].split(";"):
        g=ns["body"](p); c=[z for z in C if ns["dist"](g,z[1:3])<1.2]; s=[z for z in S if ns["dist"](g,z[1:3])<1.2]
        print("  ",p.split(",")[3],p[:9],"처음 본 %s"%([f"{z[0]:.0f}s conf {z[3]:.2f}" for z in s][:2]),"후보 %s"%([f"{z[0]:.0f}s conf {z[3]:.2f} 거리 {ns['dist'](g,z[1:3]):.2f}" for z in c]))
    print("   그 밖: 후보",[z for z in C if all(ns["dist"](ns["body"](p),z[1:3])>=1.2 for p in PP[q].split(";"))],"추적",[tuple(round(v,2) for v in z) for z in S if all(ns["dist"](ns["body"](p),z[1:3])>=1.2 for p in PP[q].split(";"))])
