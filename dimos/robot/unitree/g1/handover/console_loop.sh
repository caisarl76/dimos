#!/usr/bin/env bash
# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# The key console's restart loop (run it in a tmux pane):
#   console_loop.sh --session-dir DIR [console arguments]
# After a non-zero exit it waits 0.2 s and starts the console again with --restart, at most 3 times in a row;
# a run longer than 60 s resets the count. Exit code 0 (a normal quit) ends the loop. Exit codes 2 (the deploy port
# is in use) and 3 (another console holds the relay lock) also end it: a restart cannot fix them. The console alone
# holds the relay lock; this script takes no lock.
# Environment: PYTHON (default python3), CONSOLE_LOOP_RESET_S (default 60), CONSOLE_LOOP_MAX (default 3).

set -u

python="${PYTHON:-python3}"
reset_s="${CONSOLE_LOOP_RESET_S:-60}"
max_restarts="${CONSOLE_LOOP_MAX:-3}"
restarts=0
restart_flag=()

while true; do
    started=$SECONDS
    "$python" -m dimos.robot.unitree.g1.handover.console "$@" "${restart_flag[@]}"
    code=$?
    if [ "$code" -eq 0 ]; then
        exit 0
    fi
    if [ "$code" -eq 2 ] || [ "$code" -eq 3 ]; then
        echo "console_loop: the console exited with code $code (port in use or console lock held): not restarting" >&2
        if [ -t 0 ]; then stty sane 2>/dev/null; fi
        exit "$code"
    fi
    if [ $((SECONDS - started)) -gt "$reset_s" ]; then
        restarts=0
    fi
    if [ "$restarts" -ge "$max_restarts" ]; then
        echo "console_loop: the console exited with code $code; $max_restarts restarts in a row: giving up" >&2
        if [ -t 0 ]; then stty sane 2>/dev/null; fi
        exit "$code"
    fi
    restarts=$((restarts + 1))
    echo "console_loop: the console exited with code $code; restart $restarts of $max_restarts" >&2
    sleep 0.2
    restart_flag=(--restart)
done
