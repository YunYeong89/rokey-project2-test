# pub.sh <파일...> : 밤샘 Release 에 올린다 (같은 이름은 바꿔 올림). 50 MB 넘으면 안 올림
for f in "$@"; do s=$(stat -c%s "$f"); [ $s -gt 52428800 ] && { echo "$f 가 50 MB 를 넘음"; continue; }; gh release upload int4-night2-20261213 "$f" -R YunYeong89/rokey-project2-test --clobber && echo "올림 $(basename $f) $((s/1024)) KB"; done
