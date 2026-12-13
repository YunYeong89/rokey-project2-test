until grep -q ALLDONE ~/ares_logs/int4slam/s2.out; do python3 -c "import time;time.sleep(2)"; done
bash ~/ares_logs/int4slam/bin/ppltest.sh S3_people_solid "1.9,1.3,0;3.4,2.9,90;4.9,0.4,180"; echo ALLDONE
