P="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; B=~/ares_logs/int4slam/bin
MODE=off bash $B/go.sh off1 "$P"; echo "--- off1 끝"; bash $B/go.sh on1 "$P"; echo "--- on1 끝"; CAM=1 REC=1 bash $B/go.sh shadow3 "$P"; echo "--- shadow3 끝"
for r in off1 on1 shadow3; do echo "$r: $(tail -1 ~/ares_logs/int4slam/$r/perf.txt)"; done; for r in on1 shadow3; do python3 $B/show1.py ~/ares_logs/int4slam/$r; done; nvidia-smi --query-compute-apps=pid,name --format=csv
