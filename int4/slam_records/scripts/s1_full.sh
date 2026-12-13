P="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; export NOFILM=1
while tmux has-session -t s1short 2>/dev/null; do python3 -c "import time;time.sleep(2)"; done
bash $B/one.sh S1_off "$P" --slam off; bash $B/one.sh S1_on "$P" --slam shadow; REPO=$W/old_code bash $B/one.sh S1_old "$P"
echo ALLDONE
