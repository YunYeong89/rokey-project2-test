W=~/ares_logs/int4slam; V=$W/yoloval;
cd $V; for q in "val 0 300 20261214" "empty 1 220 20261215"; do set -- $q; echo "## $1 $(date +%T)"; EMPTY=$2 timeout 1500 ~/isaacsim/python.sh ~/ares-int4/int4/tools/gen_val.py $V/gen_test1.py $V/$1 $3 $4 > $V/$1.log 2>&1; echo "exit $?"; grep DATASET $V/$1.log | tail -1; done; echo GENDONE
