#!/bin/bash
# side.sh <왼쪽.mp4> <오른쪽.mp4> <출력.mp4> : 좌우로 붙이기 (둘 다 시뮬 시간 1배속, 짧은 쪽은 마지막 화면으로 채움)
ffmpeg -v error -y -i "$1" -i "$2" -filter_complex "[0:v]tpad=stop_mode=clone:stop_duration=60[a];[1:v]tpad=stop_mode=clone:stop_duration=60[b];[a][b]hstack,format=yuv420p[o]" -map "[o]" -t "$(for f in "$1" "$2"; do ffprobe -v error -show_entries format=duration -of csv=p=0 "$f"; done | sort -n | tail -1)" -c:v libx264 -preset veryfast -crf 24 -movflags +faststart "$3"
