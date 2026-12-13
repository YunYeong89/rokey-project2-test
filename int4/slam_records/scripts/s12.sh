B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
echo "== run.py 짧은 시험"; rm -rf $W/S12_runpy; bash $B/run.sh S12_runpy "$PA" --slam on; python3 -c "import time;time.sleep(45)"; tail -1 $W/S12_runpy/sim.log | cut -c1-200; cat $W/S12_runpy/sup.log; bash $B/off.sh S12_runpy; echo "남은 것:"; bash $B/left.sh; echo RUNPYDONE
export RUNNER=run_launch.sh EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused
echo "== full_mission"; NOFILM=1 bash $B/one.sh S12_full "$PA" slam:=on; echo FULLDONE
echo "== robot_sim + control_center"; SPLIT=1 REC=1 bash $B/one.sh S12_split "$PA" slam:=on; echo ALLDONE
