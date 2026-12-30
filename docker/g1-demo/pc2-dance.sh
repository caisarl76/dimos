#!/usr/bin/env bash
# Recorded whole-body dances on the robot's own PC2 through the stock SONIC deploy (RUNBOOK.md,
# "Dance on PC2"). A person presses Play on the dance page; the person at this terminal engages
# SONIC control and stops the dance. Only a person engages or disengages; the page cannot.
#
#   workstation   pc2-dance.sh deploy [ssh-host]   copy this checkout to ~/dimos-dance on PC2, install
#   workstation   pc2-dance.sh deploy --local DIR  only the copy step, into a local directory (a check)
#   PC2           pc2-dance.sh run [options]       print the stock deploy command (start it first, in
#                                                  its own terminal), then run the blueprint here.
#                                                  Options go to dimos run, e.g.
#                                                  --sonicmotionplayer.kit-dir=~/dance/kit
#   PC2           pc2-dance.sh engage              start SONIC control in the planner (robot stands)
#   PC2           pc2-dance.sh keys [--port N]     key console, open it before Play: p pause, i return,
#                                                  q quit (one keypress, no start-up). f/SPACE (freeze)
#                                                  only with --enable-freeze (not yet validated on hardware)
#                                                  --walk-max-s N adds the walk keys 8 2 4 6 5 (blueprint
#                                                  with --sonicmotionplayer.walk-enabled=true)
#   PC2           pc2-dance.sh show <motion>[:<line>]... [options]   show console: each act is its
#                                                  voice line, then its dance, in a loop. s start or
#                                                  go on, w wait after the running dance, e end the
#                                                  show (closing motion and line), p pause, i return,
#                                                  q quit. Use it in place of keys.
#                                                  8 2 4 6 walk and turn while the loop waits (run
#                                                  with --sonicmotionplayer.walk-enabled=true),
#                                                  5 or SPACE stand. With --step MOTION...: t
#                                                  plays one step-in-place motion (ankle heat).
#   PC2           pc2-dance.sh event [options]     the 12/23 event on 224 in one show console: the
#                                                  three dances (key d) and the greeter acts (key g;
#                                                  no time limit). d or g chooses, s starts from
#                                                  the first act. Options as for show, e.g.
#                                                  --walk-max-s 3
#   PC2           pc2-dance.sh tmux [options]      the four terminals of the event in one tmux window
#                                                  (session g1-show): 1 SONIC deploy, 2 blueprint,
#                                                  3 engage, 4 event console (options go to it).
#                                                  Each command is typed, NOT run: press Enter in
#                                                  that order. Run it again to come back to the
#                                                  session. Never kill the session while the deploy
#                                                  runs: the robot then loses its joint torque
#                                                  Another robot's commands come from SONIC_DEPLOY
#                                                  (1), DANCE_RUN_OPTIONS (2) and DANCE_CONSOLE (4)
#   PC2           pc2-dance.sh pause               the dance slows to a stop and holds that pose
#   PC2           pc2-dance.sh return              pause, then return to the start pose, then planner
#   PC2           pc2-dance.sh freeze              NOT YET VALIDATED ON HARDWARE: starts slowing down at
#                                                  once, without waiting for level feet, then a slow return
#   PC2           pc2-dance.sh play <name> [--no-music]   play without the page
#   PC2           pc2-dance.sh disengage           stop SONIC control (only when no dance runs)
#   PC2           pc2-dance.sh stop                return a running dance, wait for it, then dimos stop
#
# The page listens on every PC2 interface: anyone on the network can press Play. MCP (pause,
# return, play, stop) stays on loopback: only a shell on PC2 can use it.
# PYTHON (default .venv/bin/python) runs the CLI as `python -m dimos.cli.entry` from this checkout.
set -euo pipefail
cd "$(dirname "$0")/../.."
DEST=${PC2_DANCE_DIR:-dimos-dance}  # under the PC2 user's home
PYTHON=${PYTHON:-.venv/bin/python}
dimos() { "$PYTHON" -m dimos.cli.entry "$@"; }
# Operator RPCs are not MCP tools: call them over the module RPC, as RUNBOOK.md does elsewhere.
operator() {
  "$PYTHON" -c "from dimos.porcelain.dimos import Dimos
a = Dimos.connect()
try:
    print(a.SonicMotionPlayer.$1())
finally:
    a.stop()"
}
# What deploy copies: tracked files plus untracked, not ignored ones, from the working tree.
SOURCES=(pyproject.toml uv.lock .python-version setup.py MANIFEST.in README.md dimos docker/g1-demo)
copy() {  # $1: rsync destination, host:dir/ or a local dir/
  # ponytail: files deleted from git stay at the destination; remove it for a clean copy.
  git ls-files -z --cached --others --exclude-standard -- "${SOURCES[@]}" |
    rsync -a --from0 --files-from=- . "$1"
}
source_commit() {
  git rev-parse HEAD
  git diff --quiet HEAD -- "${SOURCES[@]}" || echo '+ uncommitted changes'
  [[ -z $(git ls-files --others --exclude-standard -- "${SOURCES[@]}") ]] || echo '+ untracked files'
}
STOCK_DEPLOY='cd ~/GR00T-WholeBodyControl/gear_sonic_deploy && source scripts/setup_env.sh && export LD_PRELOAD="$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddsc.so:$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddscxx.so" && bash deploy.sh --cp policy/sonic_v1_1/model --obs-config policy/sonic_v1_1/observation_config.yaml --input-type zmq_manager --output-type zmq --zmq-host localhost real'
STOCK_DEPLOY=${SONIC_DEPLOY:-$STOCK_DEPLOY}  # a robot with another controller (222) names it

case ${1:-} in
  deploy)
    if [[ ${2:-} == --local ]]; then
      dir=${3:?usage: $0 deploy --local DIR}
      mkdir -p "$dir"
      copy "$dir/"
      source_commit > "$dir/SOURCE_COMMIT"
      echo "copied to $dir ($(paste -sd' ' "$dir/SOURCE_COMMIT"))"
      exit 0
    fi
    host=${2:-pc2_1}
    ssh "$host" "mkdir -p $DEST"
    copy "$host:$DEST/"
    source_commit | ssh "$host" "cat > $DEST/SOURCE_COMMIT"
    ssh "$host" "cd $DEST && PATH=\$HOME/.local/bin:\$PATH CIBUILDWHEEL=1 uv sync --frozen --no-default-groups --extra agents --extra web --extra sonic-feedback && .venv/bin/python -c 'import dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_dance'"
    echo "deployed to $host:~/$DEST ($(git rev-parse --short HEAD))"
    ;;
  run)
    echo "Start the stock deploy first, in its own terminal, and wait for 'Init Done':"
    echo "  $STOCK_DEPLOY"
    echo
    # Only the page on the LAN. MCP is pinned to loopback so a global listen_host on PC2 cannot open it.
    dimos --viewer none run unitree-g1-sonic-dance --mcpserver.host=127.0.0.1 --sonicdancepage.host=0.0.0.0 "${@:2}"
    ;;
  engage | disengage)
    operator "$1"
    ;;
  pause)
    dimos mcp call pause_motion
    ;;
  return)
    dimos mcp call stop_motion
    ;;
  freeze)
    dimos mcp call freeze_motion
    ;;
  keys)
    exec "$PYTHON" -m dimos.robot.unitree.g1.sonic_dance_keys "${@:2}"
    ;;
  show)
    exec "$PYTHON" -m dimos.robot.unitree.g1.sonic_show "${@:2}"
    ;;
  event)
    # bad_hit first: only its line greets. The kit and the lines are the show's folders on 224.
    # --lines-dir ends the greeter list: a mistyped option (—walk-max-s 2) is then refused at
    # start-up, not taken as a greeter act that stops the loop when the shuffle reaches it.
    exec "$PYTHON" -m dimos.robot.unitree.g1.sonic_show \
      bad_hit:12_dance_bad catch_long:13_dance_catch kiss_shake:15_dance_kiss \
      --after wave_hello_mirror --closing closing_talk:14_closing --act-s 65 \
      --step step_in_place step_in_place_mirror \
      --greeter greet_invite:06_invite greet_take:07_take greet_entrance:10_entrance \
      greet_wave:16_wave_aix \
      --lines-dir "${SHOW_LINES_DIR:-$HOME/jihun/show-lines}" "${@:2}"
    ;;
  tmux)
    S=g1-show
    # Its own tmux server without the user's tmux settings: nothing there ends the session on a lost
    # ssh link or sends keys to all panes, and the bindings below touch no other session.
    t() { tmux -L "$S" -f /dev/null "$@"; }
    if [[ -n ${TMUX:-} ]]; then
      echo "run it in a plain terminal, not inside tmux: only then one person has the keys" >&2
      exit 1
    fi
    if t has-session -t "=$S" 2>/dev/null; then
      if [[ $(t show-options -qv -t "=$S:" @ready) != 1 ]]; then
        echo "tmux session $S is not ready: another call is setting it up (try again in 5 s), or a" >&2
        echo "set-up failed. If NOTHING was started in it: tmux -L $S kill-session -t $S" >&2
        exit 1
      fi
      echo "tmux session $S exists: back to it (nothing typed, options not used)"
    else
      me=docker/g1-demo/pc2-dance.sh
      titles=("1 SONIC deploy: wait for Init Done (stop: O, robot held)"
        "2 blueprint: after Init Done; wait for Dance page serving AND Blueprint started"
        "3 engage: after Blueprint started; go on only with 'confirmed: the deploy reports ...'"
        "4 event console: after 3 is confirmed; wait for READY")
      options=""
      (($# > 1)) && printf -v options ' %q' "${@:2}"  # as typed: no newline, nothing expanded
      show_options="--sonicmotionplayer.kit-dir=~/jihun/show-kit --sonicmotionplayer.music-volume=100 --sonicmotionplayer.walk-enabled=true --sonicdancepage.host=127.0.0.1"
      commands=("$STOCK_DEPLOY"
        "$me run ${DANCE_RUN_OPTIONS:-$show_options}"
        "$me engage"
        "${DANCE_CONSOLE:-$me event}$options")
      ids=("$(t new-session -d -s "$S" -n show -c "$PWD" -x 220 -y 50 -P -F '#{pane_id}')")
      for _ in 1 2 3; do
        ids+=("$(t split-window -t "$S:show" -c "$PWD" -P -F '#{pane_id}')")
        t select-layout -t "$S:show" tiled >/dev/null
      done
      # The mouse only chooses the pane the keys go to. With tmux's own mouse bindings the wheel or a
      # drag opens the scroll mode, where the stop keys do not reach the console, the right button
      # has a menu that kills the pane (the deploy). In the scroll mode a drag ends it unseen, so that
      # the q meant for it closes the console, and the wheel over another pane takes the keys there.
      t unbind-key -a -T root
      t bind-key -T root MouseDown1Pane select-pane -t =
      for table in copy-mode copy-mode-vi; do
        for event in MouseDrag1Pane MouseDragEnd1Pane DoubleClick1Pane TripleClick1Pane \
          WheelUpPane WheelDownPane; do
          t unbind-key -T "$table" "$event"
        done
      done
      t set-option -t "$S" mouse on
      t set-option -w -t "$S:show" pane-border-status top
      t set-option -w -t "$S:show" pane-border-format \
        '#{?pane_active,#[reverse]#{?pane_in_mode, SCROLLING - KEYS DO NOT WORK - PRESS q , KEYS GO HERE },#{?pane_in_mode, scrolling ,}} #{@title} '
      sleep 2  # the shells' start-up: the text would show twice, not be lost
      for i in 0 1 2 3; do
        t set-option -p -t "${ids[i]}" @title "${titles[i]}"
        t send-keys -t "${ids[i]}" -l "${commands[i]} "  # the space: tmux reads a last ; itself
      done
      t select-pane -t "${ids[0]}"
      t set-option -t "$S" @ready 1
    fi
    # -d: one operator. The client of a lost ssh link, or a second person, is put out.
    t attach -d -t "=$S"
    ;;
  play)
    [[ -n ${2:-} ]] || { echo "usage: $0 play <name> [--no-music]" >&2; exit 2; }
    music=true
    [[ ${3:-} == --no-music ]] && music=false
    dimos mcp call play_motion --json-args "{\"name\": \"$2\", \"music\": $music}"
    ;;
  stop)
    # The dance first, and wait for its ending: dimos stop alone also ends it safely, but inside
    # the worker's 10 s shutdown budget.
    SECONDS=0
    while ((SECONDS < 30)); do
      reply=$(dimos mcp call stop_motion 2>&1) || break
      echo "$reply"
      [[ $reply == *"No motion is running."* ]] && break
      sleep 0.5
    done
    dimos stop
    ;;
  *)
    sed -n '2,47p' "$0" >&2
    exit 2
    ;;
esac
