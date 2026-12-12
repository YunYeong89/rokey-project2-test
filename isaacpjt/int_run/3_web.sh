#!/usr/bin/env bash
# 터미널 3: 관제 웹 → http://localhost:5173
cd ~/ares-int/ui_web && exec npm run dev -- --port 5173 --strictPort
