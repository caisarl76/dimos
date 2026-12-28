# G1 병 전달: 운영 절차서

## 목적과 범위

이 문서는 로봇 222(`pc2_222`)에서 G1 병 전달을 운영하는 방법을 안내한다.
로봇은 사람에게 음료 병을 건넨다. LLM 에이전트가 운영자의 요청을 스킬로 전달한다.

다루는 내용은 다음과 같다.

- PC2 설치
- 시작 순서
- 콘솔 키
- 정지, 재개, 실패 경로
- 시도 채점
- 로봇 동작이 필요 없는 점검 두 가지

설계는 다루지 않는다. 설계는 `docs/superpowers/specs/2026-12-17-g1-bottle-handover-skill-design.md`를 본다.

용어는 다음과 같다.

- **SONIC**은 로봇의 전신 컨트롤러다. PC2에서 도는 프로그램을 **deploy**라고 부른다.
- **Console**(콘솔)은 키 콘솔이다. deploy로 패킷을 보내는 유일한 프로세스다.
- **Module**(모듈)은 DimOS 모듈 `BottleHandover`다. 동작을 계획하고 프레임을 콘솔로 보낸다.
- **Engage**(인게이지)는 planner에서 SONIC 제어를 시작하는 것이다. 사람만 콘솔 키 `e`로 한다.
- **Case**(케이스)는 로봇 앞에서 병을 받치는 상자다. 손으로 놓는다.
- **READY**는 팔을 든 채 첫 시도를 기다리는 상태다.

SONIC의 시작과 종료, 인게이지, 모듈 실행의 수락은 사람이 한다. 어떤 스킬도 이를 할 수 없다.

## What runs where

| Process | Machine | Port |
|---|---|---|
| SONIC deploy | PC2 (222) | 5556에서 수신(콘솔 명령), 5557로 피드백 발행 |
| Camera (`composed_camera`) | PC2 (222) | 5555 |
| Key console (`console_loop.sh`) | PC2 (222), tmux 안 | 5556 바인드 |
| Module, agent and MCP server (`dimos run unitree-g1-bottle-handover-agentic`) | PC2 (222) | MCP 서버 9990 (`McpServerConfig.port`) |
| `dimos humancli` | PC2 (222) | 없음 |
| Policy server | 워크스테이션 `192.168.0.62` | 5571 |
| VLM server (`qwen3-vl-4b`) | 워크스테이션 `192.168.0.62` | 8301 |
| LLM provider | 외부 | PC2의 `.env`에 적은 base URL |

정책 서버와 VLM 서버는 행사 환경과 공유한다. 행사에서 더 쓰지 않을 때까지 로봇 작업을 시작하지 않는다.

## Preflight

무엇이든 시작하기 전에 아래를 모두 한다.

1. 로봇은 갠트리나 로프로 받친다. 팔은 로봇이 선 상태에서 움직인다. 자립 상태로 돌리지 않는다.
2. 케이스 제거 규칙이다. 케이스는 팔을 든 뒤에 들어온다. 팔을 내리기 전에 치워야 한다. 코드는 케이스를 볼 수 없다. 에이전트가 말을 잘못 알아듣고 너무 일찍 내릴 수 있다. 케이스가 정말 없을 때만 "케이스 치웠다"고 말한다.
3. `h` 키를 알아 둔다. 모듈이 죽으면 팔이 60 s 뒤에 저절로 내려간다. 케이스가 그대로면 위험하다. `h`는 시간 제한 없이 팔을 붙든다. 케이스가 아직 있으면 바로 누른다. 이후 `l`로 팔을 내린다.
4. 포트 5556이 비어 있다. 콘솔 하나만 바인드할 수 있다. 콘솔이 코드 2로 끝나면 다른 프로세스가 포트를 쓰는 것이다(Troubleshooting 참고).
5. 워크스테이션의 정책 서버와 VLM 서버가 돌고 있고 행사 환경이 이를 쓰지 않는다.
6. 사용자가 SONIC deploy 터미널 앞에 있다. SONIC은 그곳에서 `O`로만 끝낸다.

## Install on PC2

새 폴더 `~/jihun/dimos-handover`를 쓴다. PC2의 기존 폴더는 바꾸지 않는다.

워크스테이션에서, 이 체크아웃 위치에서 실행한다.

```bash
PC2_DANCE_DIR=jihun/dimos-handover docker/g1-demo/pc2-dance.sh deploy pc2_222
```

`deploy` 하위 명령은 체크아웃을 PC2의 `~/jihun/dimos-handover`로 복사하고 `uv sync`를 실행한다. 그 뒤 자체 점검으로 dance 블루프린트를 import한다.

그다음 PC2에서 전달 코드를 점검한다.

```bash
ssh pc2_222 'cd ~/jihun/dimos-handover && .venv/bin/python -c "import dimos.robot.unitree.g1.blueprints.agentic.unitree_g1_bottle_handover_agentic"'
```

ready-pose 파일 두 개를 모두 불러온다. 파일은 `dimos/robot/unitree/g1/handover/data/`에 있다.

```bash
ssh pc2_222 'cd ~/jihun/dimos-handover && .venv/bin/python -c "
from pathlib import Path
from dimos.robot.unitree.g1.handover.loop_motion import load_ready_pose
d = Path(\"dimos/robot/unitree/g1/handover/data\")
for name in (\"ready_pose_261026_candA.npz\", \"ready_pose_261020_ep76.npz\"):
    load_ready_pose(d / name)
    print(\"loaded\", name)
"'
```

`loaded ...` 두 줄이 모두 나와야 한다. 콘솔은 `ready_pose_261026_candA.npz`를 쓴다.

PC2의 LLM 접근 설정이다. 제공자 base URL과 키를 PC2의 `~/jihun/dimos-handover`에 있는 `.env` 파일에 적는다.

```
OPENAI_BASE_URL=<provider base URL>
OPENAI_API_KEY=<key>
```

키를 이 문서, 스크립트, 셸 히스토리에 적지 않는다. 파일 모드는 `600`으로 둔다.

TODO(user): `deploy`의 `uv sync`는 extras `agents`, `web`, `sonic-feedback`를 설치한다. PC2에서 `import dimos.robot.unitree.g1.handover.console`과 `import dimos.robot.unitree.g1.handover.module`이 되는지 확인한다. 패키지가 없어 import가 실패하면 추가할 extra의 이름을 적는다. 이 문서는 그 이름을 모른다.

## Start order

콘솔용으로 PC2에서 tmux 세션 하나를 쓴다. deploy와 카메라는 `/home/jihun/aix-1223/222-bottle/handover_panes.sh`가 만드는 기존 `g1-handover` tmux 세션(pane `T0`, `T1`)에서 돌려도 된다. 명령은 직접 입력하고 이 순서대로만 Enter를 누른다.

1. **Deploy (`handover_panes.sh`의 T1).** PC2에서 SONIC deploy를 시작한다. 명령은 스크립트의 T1 줄이다.

   ```bash
   ssh -t pc2_222 'cd ~/GR00T-WholeBodyControl-deploy-20261027/gear_sonic_deploy && { conda deactivate 2>/dev/null; source scripts/setup_env.sh; export LD_PRELOAD=$PWD/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddsc.so:$PWD/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddscxx.so; just run g1_deploy_onnx_ref enP8p1s0 policy/sonic_v1_1/model_decoder.onnx reference/example/ --obs-config policy/sonic_v1_1/observation_config.yaml --encoder-file policy/sonic_v1_1/model_encoder.onnx --planner-file planner/target_vel/V2/planner_sonic.onnx --input-type zmq_manager --output-type all --zmq-host localhost --harness-planner-hold; }'
   ```

   사용자가 시작하고 초기화가 끝날 때까지 기다린다.

2. **Camera (`handover_panes.sh`의 T0).**

   ```bash
   ssh -t pc2_222 'cd ~/GR00T-WholeBodyControl && .venv_camera/bin/python -u -m gear_sonic.camera.composed_camera --ego-view-camera realsense --realsense-enable-depth --port 5555'
   ```

3. **Console, tmux 안에서 재시작 루프로.** PC2의 새 tmux pane에서 실행한다.

   ```bash
   cd ~/jihun/dimos-handover
   PYTHON=.venv/bin/python dimos/robot/unitree/g1/handover/console_loop.sh \
     --session-dir ~/jihun/dimos-handover/sessions/handover-$(date +%m%d-%H%M)
   ```

   `--session-dir` 뒤의 폴더가 세션 폴더다. 콘솔과 모듈이 여기에 시도 파일을 쓴다. 세션마다 새 폴더를 쓴다. 이 pane은 키를 받으므로 포그라운드에 둔다.

   그 밖의 콘솔 옵션은 `--slow`(기본 4), `--countdown`(기본 60 s), `--deploy`, `--feedback`, `--runtime-dir`, `--listen-only`, `--restart`이다. 보통은 쓰지 않는다. `--restart`는 루프가 직접 붙인다.

   `console_loop.sh`의 환경 변수는 `PYTHON`(기본 `python3`), `CONSOLE_LOOP_RESET_S`(기본 60), `CONSOLE_LOOP_MAX`(기본 3)이다.

4. **Engage: 콘솔에서 `e`를 누른다.** 콘솔이 인게이지 명령을 한 번 보낸다. 로봇이 planner에서 선다. `[planner engaged]`로 시작하는 콘솔 상태 줄이 나올 때까지 기다린다.

5. **Module and agent.** PC2의 다른 pane에서 실행한다.

   ```bash
   cd ~/jihun/dimos-handover
   .venv/bin/python -m dimos.cli.entry --viewer none run unitree-g1-bottle-handover-agentic
   ```

6. **Accept: 콘솔에서 `a`를 누른다.** 콘솔이 대기 중인 가장 새 모듈 실행을 수락한다. `session ... accepted`가 보인다. 모듈은 콘솔에서 세션 폴더를 알아낸다.

7. **에이전트와 대화한다.** PC2의 세 번째 pane에서 `.venv/bin/python -m dimos.cli.entry humancli`를 실행한다.

콘솔에 `e refused: the console restarted less than 5.5 s ago`가 나오면 5.5 s를 기다렸다가 `e`를 다시 누른다. 인게이지가 확인을 기다리는 동안(최대 5 s)에는 `e`가 거부된다: `e refused: an engage is outstanding`. 5 s 뒤에도 planner가 확인되지 않으면 콘솔이 fault를 보인다. 다시 하려면 `e`, 3 s 안에 `e`, 입력어 `restarted` 순서다.

## Talking to the agent

`dimos humancli`에 짧은 요청을 입력한다. 에이전트는 요청마다 스킬 하나를 부른다. 동작 요청 세 가지는 서로 따로다.

1. "Raise the arm."
2. "Hand over N bottles." 팔이 준비되고 케이스와 병이 자리에 놓인 뒤에만 한다.
3. "The case is gone, please finish." 이 요청이 팔을 내린다.

툴 업데이트는 보고일 뿐이다. 동작을 허락하지 않는다. 업데이트가 오면 에이전트는 다음 요청을 기다린다.

스킬은 다음과 같다.

| Skill | What it does |
|---|---|
| `prepare_bottle_handover()` | planner에서 제어를 넘겨받아 오른팔을 READY로 든다. 바로 반환하고 툴 업데이트가 `ready_id`를 준다. |
| `start_bottle_handover(count, ready_id)` | READY에서 `count`번 시도한다. 시도는 모두 센다. 정지로 끝난 시도도 센다. 정지하면 횟수가 끝난다. |
| `confirm_bottle_taken(trial_id)` | 사람이 병을 가져갔는데 팔이 느끼지 못했다고 말할 때 쓴다. |
| `stop_bottle_handover()` | 콘솔에 로봇을 바로 멈추라고 요청한다. 항상 허용된다. 답은 `Stop sent ...; not confirmed yet`이다. 정지는 `freeze_id`를 주는 업데이트로만 확인된다. 그때까지 확실한 정지는 `SPACE`다. 답이 `Stop NOT applied`이면 콘솔이 이 모듈 실행을 잡고 있지 않다(`a` 키 전이거나 retire 뒤). 그때는 `SPACE`만 멈춘다. |
| `resume_bottle_handover(freeze_id)` | 정지나 가드 동결을 푼다. 시도 중 정지한 뒤에는 팔이 READY로 가서 머문다. 시도를 더 하려면 새로 시작해야 한다. |
| `finish_bottle_handover(ready_id)` | 팔을 내리고 로봇을 SONIC planner에 돌려준다. 케이스가 치워졌다고 말한 뒤에만 한다. |
| `bottle_handover_status(probe=False)` | 상태를 JSON으로 보여 준다. `probe=true`이면 정책 서버에 모델을 묻고 VLM에 가장 새 카메라 프레임으로 질문 하나를 한다. 동작은 없다. |

id(`ready_id`, `trial_id`, `freeze_id`)는 가장 새 툴 업데이트에서 얻는다. 오래된 id는 거부된다.

에이전트를 다시 시작한 뒤 첫 요청은 `bottle_handover_status()`다.

한 세션의 순서는 이렇다. 팔을 들고, 케이스와 병을 놓고, N번 시도를 시작하고, 케이스를 치우고, "케이스 치웠다"고 말하면 에이전트가 팔을 내린다.

## Console keys and typed words

콘솔은 키를 하나씩 읽는다. 입력어를 칠 때를 빼고는 Enter가 없다.

| Key | Effect |
|---|---|
| `SPACE` | 바로 정지한다. 콘솔이 붙들고 마지막 패킷을 다시 보낸다. 누를 때마다 새 `freeze_id`로 동결을 건다. 이미 동결 중이어도 같다. 이전 `freeze_id`로는 재개되지 않는다. 입력어를 치는 중에도 항상 동작한다. |
| `e` | 인게이지. deploy가 이미 planner에 있으면 거부된다. 인게이지가 확인을 기다리는 동안에도 거부된다. 콘솔 재시작 후 5.5 s 동안도 거부된다. deploy 재시작 뒤에는 입력어 `restarted`를 본다. |
| `a` | 대기 중인 가장 새 모듈 실행을 수락한다. 콘솔 재시작 후 5.5 s 동안은 거부된다. 새 실행은 확인된 PLANNER이거나 첫 인게이지 전일 때만 수락된다. |
| `l` | 복구 중에 지금 이어 간다(팔을 내리고 planner로 반납한다). 항상 한 줄을 찍는다. `lowering now`, 또는 내리지 않는 이유(`l ignored: ...`, `l refused: ...`)다. `PLANNER is not confirmed ...: no PLANNER command is sent; l measures the hold again` 뒤에는(복구 중에만, 2 s 전환 기한이 지난 뒤에만) `l`이 hold를 다시 측정한다. 같은 틱에 `SPACE`가 들어오면 무시된다(`l ignored: SPACE in the same tick`). `l`을 다시 누른다. |
| `+` | 복구 중, 하강이 시작되기 전에 카운트다운에 60 s(`--countdown` 값)를 더한다. 팔이 내려가는 중에는 거부된다(`+ refused: the lowering runs; SPACE stops`). |
| `h` | 복구 중, 하강이 시작되기 전에 시간 제한 없이 붙든다. 나중에 `l`로 내린다. `h`는 하강을 멈추지 않는다. 그때는 거부된다(`h refused: the lowering runs; SPACE stops`). 멈추려면 `SPACE`를 쓴다. |
| `s` | 판정이 없는 가장 오래된 시도를 성공으로 채점한다. |
| `1` to `8` | 사유를 달아 실패로 채점한다(아래 참고). |
| `q` or Ctrl-C | 종료한다. 아래를 본다. |

입력어는 단어를 치고 Enter를 누른다. Esc는 취소한다. 단어는 20 s 뒤 시간 초과된다. SPACE는 여전히 정지시킨다.

| Word | When |
|---|---|
| `restarted` | deploy를 다시 시작한 뒤, 또는 인게이지가 5 s 안에 확인되지 않은 뒤. `e`를 누르고 3 s 안에 `e`를 다시 누른 뒤 `restarted`를 친다. SONIC이 다시 시작되었음을 확인하는 절차다. |
| `yes` | 로봇이 POSE에 있을 수 있을 때 `q`를 확인하려면 친다. |

`q`는 확인된 PLANNER이고 POSE를 요청하는 모듈 프레임이 없을 때만 바로 종료한다. 그 밖에는 콘솔이 `yes`를 묻는다. 전환이 대기 중이면 거부한다. 종료가 승인되면 콘솔은 프레임도 전환도 더 실행하지 않는다.

키 `1`부터 `8`까지의 실패 사유는 다음과 같다.

1. did not reach the object
2. grasp failed / missed
3. dropped the object
4. wrong object / target
5. collision (table, knocked over)
6. stalled / froze
7. safety stop (watchdog)
8. other

## Stop and resume

- **Stop.** 콘솔에서 `SPACE`를 누르거나 에이전트에게 정지를 요청한다. 콘솔에 `FROZEN`이 나오면 로봇이 버틴다(에이전트는 그때 `freeze_id`를 받는다). 확실한 정지가 필요하면 직접 `SPACE`를 누른다. 이 정지는 비상 정지가 아니다. SONIC이 모터 제어를 계속 쥔다. `SPACE`는 그 전에 요청된 재개보다 우선한다. 그 재개는 무효가 되고 새 `freeze_id`가 필요하다. 에이전트의 정지는 콘솔이 모듈 실행을 잡고 있는 동안에만 동작한다(`Stop NOT applied` 참고).
- **Resume.** 에이전트에게 재개를 요청한다. 에이전트는 가장 새 `freeze_id`로 `resume_bottle_handover(freeze_id)`를 부른다. 가드(오래된 텔레메트리, 카메라, 정책)가 건 동결은 원인도 사라져야 풀린다. 시도 중 정지한 뒤에는 팔이 READY로 가서 머문다. 시도를 더 하려면 새 요청으로 시작한다. "늦은 것은 로봇을 움직이지 않는다"의 예외가 하나 있다: 콘솔에 늦게 도착한 재개도 대기 중인 한 스텝(작은 한 스텝 이하)을 실행시킬 수 있다. 그 뒤의 `SPACE`는 그 재개를 무효로 한다.

## If the DimOS program dies

콘솔은 모듈에서 1 s 동안 메시지를 받지 못하면 이를 알아챈다. 콘솔 자신이 1 s 넘게 멈췄다가 돌아와도 다음 틱에 같은 일을 한다. 모듈이 살아 있어도 같다. 이때 `CONSOLE STALLED for N s: holding; the countdown starts again`을 출력하고 60 s를 돌아온 시점부터 센다. 진행 중이던 하강도 멈추고 같은 60 s를 기다린다. planner를 아직 명령하지 않은 반납은 버려지고, 60 s 뒤나 `l`로 다시 시작한다. 그러면 이렇게 된다.

1. 콘솔이 마지막 패킷을 계속 보낸다. 아무것도 움직이지 않는다.
2. 콘솔이 "케이스를 치워라, 팔이 N s 뒤 내려간다"는 메시지를 낸다.
3. 마지막 유효 메시지에서 60 s가 지나면 팔을 천천히 내린다(보통보다 4배 느리게). 그 전에 다음 키를 누를 수 있다.
   - `l`: 지금 내린다.
   - `+`: 60 s 더 준다.
   - `h`: 제한 없이 붙든다.
4. 정지(`SPACE`, 또는 에이전트의 정지)가 걸려 있으면 저절로 움직이는 것은 없다. 콘솔은 `stopped: no automatic lowering; l goes on`을 한 번 찍고, 카운트다운은 찍지 않으며, 붙든 채 `l`을 기다린다.
5. planner로 되돌리는 것이 확인되면 콘솔은 `O`로 SONIC을 끝낼 때까지 측정한 유지 자세를 계속 보낸다.
6. 다시 작업하려면 모듈을 다시 시작하고(Start order, 5단계) 새 실행에 `a`를 누른다. 모듈이 살아 있으면 스스로 새 실행을 만든다. 콘솔에 대기 중이라고 나오면 `a`를 누른다.

카운트다운 안에 케이스를 치우거나 `h`를 누른다.

## If the console dies

`console_loop.sh`는 비정상 종료 뒤 콘솔을 다시 띄운다. 0.2 s를 기다리고 `--restart`를 넘긴다. 연속 최대 3번까지 다시 시작한다. 60 s보다 오래 돌면 횟수가 초기화된다. 3번 다시 시작한 뒤에는 포기한다.

종료 코드 0(정상 종료)이면 루프가 끝난다. 종료 코드 2와 3도 루프를 끝낸다(Troubleshooting 참고).

콘솔이 죽어 있는 동안에는 아무것도 보내지 않는다. deploy는 마지막 토큰을 유지한다. 모듈은 0.5 s 동안 상태를 받지 못하면 동결하고 보고한다. 재시작 뒤에는 이렇게 한다.

1. 5.5 s를 기다린다. 그 전에는 `e`와 `a`가 거부된다.
2. `a`를 누른다. 콘솔은 같은 모듈 실행을 사람 동결로 수락한다.
3. 에이전트에게 재개를 요청한다(`resume_bottle_handover(freeze_id)`).

콘솔과 모듈이 모두 죽으면 deploy는 경보 없이 마지막 토큰을 유지한다. 열린 전환은 5 s 뒤 댐핑으로 끝날 수 있다. 복구 방법은 케이스를 치우고 로봇을 받치고 deploy 터미널에서 `O`를 누르는 것이다.

## End

1. 케이스를 치운다.
2. 에이전트에게 케이스가 없다고 말한다. 에이전트가 `finish_bottle_handover(ready_id)`를 부른다. 팔이 내려가고 planner가 확인되면 툴 업데이트가 알려 준다.
3. SONIC deploy 터미널에서 `O`를 누른다. SONIC은 `O`로만 끝낸다. SONIC의 시작과 종료는 사용자가 한다. 어떤 스킬, 키, 스크립트도 하지 않는다.
4. SONIC이 끝난 뒤 콘솔을 종료하고(`q`) 모듈을 멈춘다(`dimos stop`).

## Scoring trials

결과를 본 뒤 시도마다 콘솔에서 채점한다.

- 성공은 `s`
- 실패는 사유에 맞춰 `1`부터 `8`

키 하나는 판정이 없는 가장 오래된 예약 시도를 채점한다. 콘솔은 시도 파일을 최대 10 s 기다린다. 파일이 오지 않으면 실패를 "no record"로 쓰고 `s`는 거부된다. 판정은 세션 폴더의 `results.jsonl`에 쌓인다.

합격 기준(사용자): DimOS 통합 시험은 병 위치 5곳 x 시도 2번이다. 10번 중 8번 이상이면 통과한다.

## Checks without motion (steps for the user)

첫 로봇 실행 전에 한다. 사용자의 승인이 필요하고 행사 환경이 비어 있어야 한다. 이 점검은 로봇을 움직이지 않는다. 이 문서를 쓴 에이전트는 이를 실행하지 않는다.

### Check (a): listen only, before engage

1. 카메라를 시작한다(Start order, 2단계). SONIC deploy는 돌고 있어도 되지만 인게이지하지 않는다.
2. 콘솔을 `--listen-only`로 시작한다.

   ```bash
   PYTHON=.venv/bin/python dimos/robot/unitree/g1/handover/console_loop.sh \
     --session-dir ~/jihun/dimos-handover/sessions/check-a --listen-only
   ```

   아무것도 보내지 않는다. 피드백 줄과 릴레이 줄을 출력한다.
3. 모듈을 시작하고(Start order, 5단계) `dimos humancli`를 띄운다. `a`는 누르지 않는다. listen-only 콘솔은 아무것도 수락하지 않고 상태도 발행하지 않는다. probe는 수락된 실행이 없어도 동작한다.
4. 에이전트에게 `bottle_handover_status(probe=true)`를 요청한다.

답의 `probe` 부분이 다음을 보이면 통과다.

- `served_model`이 설정된 체크포인트와 같다(정책 서버의 `info`).
- `camera_age_s`가 0.5 미만이다.
- `vlm` 아래에 VLM 답이 하나 있다(`outcome`, `reason`, `answers`). `vlm`이 `no camera frame from 127.0.0.1:5555`라고 하면 점검은 실패다.

여기서는 prewarm을 요청하지 않는다. deploy의 새 상태가 필요하다. 아무것도 보내지 않는다.

### Check (b): sending mode, engaged

1. listen-only 콘솔을 종료한다(`q`). `--listen-only` 없이, 새 `--session-dir`로 다시 시작한다.
2. `e`를 누른다. planner가 뜰 때까지 기다린다. 로봇이 planner에서 선다.
3. 모듈 실행을 위해 `a`를 누른다.
4. 다음을 만족하면 통과다.
   - 텔레메트리가 새롭고 호환된다(에이전트의 `bottle_handover_status()`에 결함이 없다).
   - 모듈이 정책 prewarm을 한 번 실행하고 보고한다(이벤트 "policy warm-up answered (served model ...)").
   - hold 프레임만 보내지고, 로봇은 planner에 서 있다.
5. 사용자가 deploy 터미널에서 `O`로 끝낸다.

이 점검에서는 에이전트에게 팔을 들라고 요청하지 않는다.

## Residual delivery risk

deploy는 바뀌지 않았다. 밖에서는 배제할 수 없는 경우가 두 가지 있다.

- deploy가 보낸 지 4 s 넘게 지나서 처리하는 planner hold. 이 hold는 deploy의 5 s 이력을 벗어났을 것이다.
- hold가 하나도 오지 않는 PLANNER 시작. 이때 deploy는 상체 override를 끈 채 기본 손 목표로 planner를 시작한다.

네이티브 러너도 같은 위험이 있다. 시뮬레이션은 0.5 s 지연된 planner 패킷과 모든 패킷 유실을 점검한다. 4 s를 넘는 지연은 시뮬레이션하지 않는다. 이는 명시된 위험으로 남는다. 이 때문에 모든 실행에서 로봇을 받친다.

시뮬레이션에서 hand-back 때 잰 값은 다음과 같다(2026-12-21).

- planner hold가 0.5 s 늦게 오면 손가락이 0.57-0.64 rad 움직인다.
- planner hold가 모두 사라지면 손가락이 1.73 rad 움직인다.
- 두 경우 모두 팔은 0.11-0.13 rad 움직인다. 보통 hand-back에서도 같다.

사용자는 이번 범위에서 이 위험을 받아들였다(2026-12-21). 실제로 쓴 완화책은 다음과 같다.

- 보통 흐름에서 hand-back은 병을 건넨 뒤에 일어난다.
- 콘솔과 deploy는 같은 컴퓨터의 loopback으로 통신한다.

POSE 진입 때와 팔 올림 때의 손목 움직임(deploy는 바뀌지 않았다). 시뮬레이션에서 잰 값이다(2026-12-22). 시작 뒤 planner 서 있는 자세는 둘 중 하나이고, 비율은 약 50/50이다. A(오른쪽 손목 roll 약 +0.24) 또는 B(약 -0.2).

- 올림 없는 휘두름. 토큰이 일정하고 팔 올림이 없어도 deploy 자체 정책이 오른쪽 손목을 자세 A에서 -0.25 쪽으로 움직일 수 있다. 0.31-0.50 rad, 1.2-1.8 rad/s. 시뮬레이션 3건에서 보였다.
- POSE 진입 직후에 시작하지 않을 때도 있다. 한 건은 hold 3.0 s 뒤에 시작했다.
- 로봇 222에서 찍은 원래 루프 기록의 POSE 진입 13번에서는 보이지 않았다(최대 0.061 rad, 0.36 rad/s).
- 팔 올림 중의 빠른 roll. 자세 B에서 올림을 시작하면 올림 시작 약 0.6 s 뒤에 오른쪽 손목 roll이 0.60-0.65 rad, 3.8-4.3 rad/s로 움직인다. 자세 A에서는 올림이 느리다(0.75-1.14 rad/s).
- 로봇 222의 원래 루프도 빠른 roll을 보인다(자세 B 기록 둘: 3.49와 2.85 rad/s, 자세 A 기록 일곱: 1.66-1.84 rad/s). 원인은 추정이며 시험하지 않았다.
- 올림은 POSE 확인 0.03 s 뒤에 시작한다. 원래는 시뮬레이션에서 1.1 s, 로봇에서 2-24 s를 기다렸다(사람이 Enter를 눌렀다). 빠른 roll은 이것으로 달라지지 않는다. 올림 전에 기다리는 방안은 열린 선택지다.

사용자는 이번 범위에서 이 위험을 받아들였다(2026-12-22).

**경고:** engage 때와 팔 올림 동안 오른손 주변에서 사람과 병을 치운다. 올림이 없어도 오른쪽 손목이 약 0.5 rad 돌 수 있고, POSE 진입 3 s 이상 뒤에 일어날 수도 있다. 올림 중에는 약 4 rad/s로 약 0.6 rad 돌 수 있다. 로봇 시험에서 이것을 먼저 확인한다. 어떤 시도 전에, 로봇을 받친 채 POSE 진입 때와 팔 올림 동안 오른쪽 손목을 지켜본다.

## Troubleshooting

| What you see | Cause and action |
|---|---|
| `console_loop: the console exited with code 2 ... not restarting` | 포트 5556이 사용 중이다. 다른 콘솔이나 옛 deploy 링크가 잡고 있다. 프로세스를 찾아(`ss -ltnp \| grep 5556`) 끝내고 루프를 다시 시작한다. 루프는 재시도하지 않는다. |
| Exit code 3 | 다른 콘솔이 릴레이 락을 쥐고 있다(`--runtime-dir`의 폴더, 기본 `$XDG_RUNTIME_DIR/dimos-g1-handover`). 다른 콘솔을 종료한 뒤 다시 시작한다. |
| `console_loop: ... 3 restarts in a row: giving up` | 콘솔이 3번 죽었다. pane과 세션 폴더의 `console_events.jsonl`을 읽는다. 원인을 고친 뒤 루프를 다시 시작한다. |
| `No camera frame from 127.0.0.1:5555. Nothing started.` | 카메라 프로세스(T0)가 돌지 않거나 5555로 발행하지 않는다. 카메라를 시작한 뒤 `prepare`를 다시 요청한다. |
| `The policy warm-up has not answered yet (...). Nothing started.` | 모듈이 `192.168.0.62:5571`의 정책 서버에서 답을 받지 못했다. 서버가 돌고 네트워크가 되는지 확인한다. 모듈이 재시도한다. 나중에 `prepare`를 다시 요청한다. |
| `The policy server serves '...', not the checkpoint '...'. Nothing started.` | 서버가 다른 모델을 돌리고 있다. 맞는 모델을 시작한다. |
| `SONIC control is not engaged ...` | 콘솔에서 `e`를 누른다. |
| `No fresh, compatible deploy telemetry. Nothing started.` | 5557의 deploy 피드백이 오래되었거나 맞지 않는다. deploy 터미널을 확인한다. |
| `a: no module session waits` | 모듈이 돌지 않거나 hello를 보내지 않았다. 모듈을 시작한다(Start order, 5단계). |
| `a refused: the deploy restarted; engage first` | deploy가 다시 시작되었다. `e`를 누르고 3 s 안에 `e`를 다시 누르고 `restarted`를 친 뒤 `a`를 누른다. |
| `e refused: the deploy is in control and not in PLANNER` | 다른 송신자가 deploy를 POSE에 붙들고 있다. 계속하기 전에 찾는다. |
| `e refused: an engage is outstanding (PLANNER not confirmed yet)` | 인게이지를 보낸 지 5 s가 안 되었다. `[planner engaged]`나 fault를 기다린다. fault 뒤에는 `e`, 3 s 안에 `e`, `restarted` 입력 순서다. |
| `frame N held: ...` 또는 `lowering held: the deploy's echoed token is behind the last pose packet` | deploy가 콘솔의 마지막 pose 패킷을 아직 따라오지 못했다(0.10 넘게 뒤처짐, 또는 에코 없음). 콘솔은 마지막 패킷을 반복하다가 에코가 따라오면 스스로 이어 간다. 1 s 넘게 기다린 프레임은 거부된다(다음 행). 복구의 하강은 제한 없이 기다린다. 눈먼 채로 내리는 키는 없다. `lowering held`가 계속되면 deploy 터미널을 확인한다. 돌아가는 길: 케이스를 빼고, 로봇을 받치고, deploy 터미널에서 `O`. |
| Fault `frame N refused: the deploy's echoed token stayed behind the last pose packet for 1 s`, `... no fresh deploy telemetry for 1 s` 또는 `... it waited N s (limit 1 s)` | 프레임이 콘솔에서 1 s 넘게 기다렸다(deploy, POSE 확인, 또는 콘솔의 짧은 멈춤 때문이다). 오래된 프레임은 deploy가 다시 응답해도 실행하지 않는다. 프레임은 버려졌고 로봇은 버틴다(가드 동결). deploy 터미널을 확인한 뒤 에이전트에게 재개를 요청한다. 다시 나오면 deploy가 패킷을 받지 않는 것이다. 케이스를 빼고, 로봇을 받치고, deploy 터미널에서 `O`. |
| Fault `frame N refused: token slew: ...` | 모듈 프레임이 마지막으로 보낸 pose 패킷에서 0.05 넘게 떨어져 있었다. 아무것도 보내지 않았고 로봇은 버틴다(가드 동결). 에이전트에게 재개를 요청한다. 다시 나오면 멈추고 보고한다. |
| Fault `... POSE switch without a usable token echo from the deploy` | deploy 피드백에 유효한 토큰이 없다. 인수가 거부되었고 로봇은 planner에 남는다. deploy가 planner에 있는 동안 콘솔의 모든 pose 패킷은 deploy가 보고한 토큰을 싣는다. 유효한 토큰이 없으면 콘솔은 pose 패킷을 보내지 않는다. deploy 터미널을 확인한다. |
| Fault `... hand-back refused: the hold disagrees with the joints measured now` | 측정과 반납 사이에 팔이 0.05 rad 넘게 움직였다. 로봇은 POSE에서 버틴다. 에이전트에게 재개를 요청하면 다시 측정한다. |
| `PLANNER is not confirmed and the hold disagrees with the joints ...` | planner 반납을 명령했으나 2 s가 지나도 확인되지 않았고, 팔이 hold에서 0.05 rad 넘게 떨어져 있다(또는 콘솔이 멈춰서 남은 hold가 없다). 명령은 나가지 않고, 저절로 다시 시도하지도 않는다. 팔이 hold로 돌아와도, `SPACE` 상태에서도 마찬가지다. 모듈이 살아 있으면 줄이 `POSE is held; resume sends a new hand-back`으로 끝난다. 로봇은 POSE에서 버틴다(가드 동결). 에이전트에게 재개를 요청한다. 복구 중이면 줄이 `l measures the hold again`으로 끝난다. `l`을 누르면 콘솔이 5 s 뒤에 hold를 새로 측정하고 다시 명령한다. planner가 늦게 확인되면 콘솔은 그것을 받아들인다(`PLANNER confirmed`). |
| `... the console only holds ...; way back: case out, O` | 콘솔은 여기서 팔을 내릴 수 없다. 모듈의 스냅숏이 없거나, 경로에서 팔의 위치를 모르거나, 재시작한 콘솔이 deploy를 POSE에서 발견했는데 수락할 모듈 실행이 없다. `l`은 거부된다. 이전 모듈 실행이 기다리면 `a`를 누른다. 아니면 케이스를 빼고, 로봇을 받치고, deploy 터미널에서 `O`. |
| Freeze `invalid policy result: the policy server serves ..., not the checkpoint ...`, 또는 응답 `The policy server serves ..., not the checkpoint ...` | 정책 서버가 설정된 체크포인트를 서빙하지 않는다. 그 서버의 action은 쓰지 않으며 prepare, start, 재개는 거부된다. 서버에 맞는 체크포인트를 띄운다. 모듈이 2 s마다 스스로 다시 확인한다. 그 뒤 에이전트에게 재개를 요청한다(팔은 READY로 간다). 추론과 식별 확인을 합쳐 1 s가 넘게 걸린 정책 응답도, 모듈이 받는 시점에 카메라 프레임이 1 s보다 오래된 응답도 쓰지 않는다(`policy result not used: ...`). `first chunk inference failed`가 나오거나 trial이 끝난다. 도착했지만 틀린 응답(유한하지 않은 값, 틀린 shape, 서버의 error 응답)은 trial을 동결한다(`invalid policy result: malformed policy reply: ...`). 응답이 없는 경우만 실패한 요청이다. 정책이 일으킨 동결(`first chunk inference failed`, `invalid policy result ...`) 뒤에는 새 워밍업이 맞는 체크포인트로 응답할 때까지 start와 재개가 거부된다. |
| `The guard freeze's cause is not gone: ...`이고 팔이 올라가 있다 | 원인이 남아 있는 동안(예: 카메라가 죽음) 에이전트는 재개할 수 없다. 팔을 내리려면 DimOS 프로그램을 멈춘다. 콘솔이 카운트다운 뒤에, 또는 `l`로 바로 팔을 내린다. |
| `The key console does not know the deploy's mode yet ... Nothing done.` | 콘솔이 재시작했고 아직 쓸 수 있는 deploy 피드백이 없거나, engage되지 않았다. 재개는 적용되지 않았고 아무것도 결정되지 않았다. 콘솔 상태에 `planner`나 `pose`가 보일 때까지 기다린 뒤 에이전트에게 다시 재개를 요청한다. |
| 콘솔 재시작 뒤 `e`를 눌렀고, `a`가 `a: no module session waits` 또는 `a refused: ...`라고 한다 | engage는 이전 콘솔이 가졌던 모듈 실행의 인계를 끝낸다. 모듈의 다음 hello(1 s 안)는 새 실행으로 기다린다. 확인된 PLANNER에서 `a`를 누른다. |
| Fault `deploy restarted (feedback index went back): engage again`가 나온 뒤 `e`가 `e: already engaged (PLANNER)` 또는 `e refused: the deploy is in control ...`라고 한다 | deploy가 다시 시작되었고 이미 상태를 내보내고 있다. 콘솔은 이 피드백에서 모드를 받지 않으며, `e`는 피드백이 3 s 동안 없어야 한다. deploy 터미널에서 리셋한다. deploy를 멈추고(`O`) 3 s 기다린 뒤 다시 시작한다(Start order, 1단계). 그다음 콘솔에서 `e`, 3 s 안에 `e`, `restarted` 입력, `a` 순서로 한다. 그때까지 콘솔은 아무것도 보내지 않고 재개는 거부된다(`... does not know the deploy's mode yet`). |
| Fault `no hold agreement in 10 s: POSE is held` | 반납이 hold를 보냈으나 10 s 동안 팔이 hold와 맞지 않았거나(0.05 rad) deploy 피드백이 오래되었다. planner 명령은 나가지 않았다. 로봇은 POSE에서 버틴다. 모듈이 살아 있으면 에이전트에게 재개를 요청한다. 복구 중이면 `l`을 누른다. |
| `CONSOLE STALLED for 0.0N s: holding`, 또는 `SPACE before the mode command: the command was not written` | 콘솔이 한 틱의 결정에서 deploy로 쓰기까지 60 ms 넘게 늦었다. 늦은 것은 쓰지 않았다. 그 틱의 패킷, hold, 모드 명령은 나가지 않았고, 명령이 나가지 않은 전환은 시작되지 않았다. 콘솔은 다음 틱에 다시 결정한다. 복구 카운트다운은 다시 시작한다(`l`로 바로 진행). `SPACE` 줄: 모드 명령 직전에 `SPACE`가 들어왔고, 다음 틱에 정지한다. 모드 명령 직전에 긴 붙여넣기가 키 버퍼를 가득 채워도 같은 줄이 나오고, 이때는 정지하지 않는다(콘솔은 그 뒤에 `SPACE`가 있는지 알 수 없다). 명령은 다음 틱에 다시 결정한다. 콘솔에 글을 붙여넣지 않는다. 이 줄이 계속 나오면 콘솔 호스트가 너무 바쁘다. 멈추고 보고한다. |
| `KEYBOARD LOST: stop key put in` | 콘솔이 자기 터미널을 더 읽을 수 없다(터미널이나 ssh 세션이 닫혔다). 콘솔이 SPACE를 누른 것과 같이 정지 키를 스스로 넣었고, 키를 더 읽지 않는다. 팔은 그 자리에 머문다. 진행 중이던 내리기는 멈추고 이어지지 않는다. 돌아가는 방법: 케이스를 치우고, 로봇을 받치고, SONIC 터미널에서 `O`를 누른다. 이전 콘솔은 `q`를 읽지 못하고 잠금을 계속 잡고 있다. `pkill -f console_loop.sh; pkill -f handover.console`로 끝낸 뒤, 닫히지 않는 터미널에서 콘솔을 다시 시작한다. |
| Freeze `module: frame N not sent within 60 ms of its decision` 또는 `module: module fault: ...`, 그리고 handover 상태의 `module_fault`가 `null`이 아니다 | 모듈이 프레임을 제때 보내지 못했거나 제어 루프에서 오류가 났다. 그 프레임은 나가지 않았고 로봇은 버틴다(가드 동결). 에이전트에게 handover 상태 확인과 재개를 요청한다. `module_fault`와 DimOS 로그에 오류가 적힌다. 다시 나오면 멈추고 보고한다. |
