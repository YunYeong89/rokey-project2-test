B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=77
bash $B/simonly.sh s_ray "--headless --lidar2 ray --lidar1 ray --no-people" "--slam shadow"
one(){ rm -rf $W/$1; mkdir -p $W/$1; (python3 -c "import time;time.sleep(45)"; exec python3 $B/watch.py $W/$1) & K=$!; SIMX="$3" bash $B/full.sh "$1" "$2" --slam shadow; kill $K; pkill -TERM -f "^python3 $B/watch.py $W/$1"; tail -1 $W/$1/perf.txt; tail -1 $W/$1/watch.csv; python3 $B/show1.py $W/$1; }
one ray8 "0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90" "--lidar1 ray"
one ray7 "-6.3,-1.8,0;1.6,4.2,90;9.0,-0.8,180" "--lidar1 ray"
nvidia-smi --query-compute-apps=pid --format=csv,noheader
