#!/bin/bash
for p in $(pgrep -f "python3 -u emu_server"); do kill $p; done
sleep 2; pgrep -fc "python3 -u emu_server"
