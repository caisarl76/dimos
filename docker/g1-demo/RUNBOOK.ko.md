---
source: RUNBOOK.md
source_hash: 1d296bd5ff93ff2322cb8b442b7c71e7738024b7ff0b06029d8f153c0646c57d
lang: ko
---

# G1 데모 런북 (docker compose)

모든 작업은 데모 워크스테이션의 이 디렉터리에서 실행한다. 1~3단계는 점검이고 4단계부터가 데모다. 로봇은 `demo.sh up`이 여는 tmux pane에서 구동한다. 각 pane에는 명령이 입력만 되어 있고 실행되지는 않은 상태이므로, 적힌 순서대로 Enter를 누른다. dimos 체크아웃은 필요 없다.
번들은 `compose.yaml`, `compose.demo.yaml`, `demo.sh`, `.env`, `volo/deploy/g1-loop/compose.yaml`
과 로드된 이미지 두 개(`dimos-g1-demo`, `volo-g1-workstation:g1-loop-final-20261028`)로 구성된다.

## 0. 새 워크스테이션, 한 번만

compose 파일 옆에 `.env`를 둔다(compose와 `demo.sh`가 모두 읽는다).

```
VOLO_DIR=./volo
PC2_SSH_HOST=unitree@192.168.0.223
PC2_222_SSH_HOST=unitree@192.168.0.222
SONIC_ENCODER=<path>/models--nvidia--GEAR-SONIC/snapshots/9c0ff22b4ffec27c5392e8e284eb2f2df7a5b4e2/sonic_v1_1/model_encoder.onnx
GEAR_SONIC_G1_DIR=<path>/g1
WORKSTATION_IP=<this machine's address on the robot network>
SSH_DIR=<path>/ssh
```

`WORKSTATION_IP`는 222의 loop profile(`policy_host`)과 loop의 VLM URL에 들어간다. 222의 harness는 이 주소로 policy 서버와 VLM 서버를 찾는다. `demo.sh`는 이 값이 없으면 시작을 거부한다(기본값 없음). `SSH_DIR`는 `id -u`가 1000이 아닐 때 필요하다. 컨테이너는 uid 1000으로 실행되어 다른 사용자의 `~/.ssh`를 읽지 못하며 이 문제는 tunnel이 "Host key verification failed"와 함께 재시작되는 증상으로 나타난다. 사본은 한 번만 만든다.

```
sudo install -d -o 1000 -g 1000 -m 700 <path>/ssh
sudo install -o 1000 -g 1000 -m 600 ~/.ssh/id_rsa <path>/ssh/id_rsa      # the key the robots accept
ssh-keyscan 192.168.0.223 192.168.0.222 | sudo tee <path>/ssh/known_hosts >/dev/null
sudo chown 1000:1000 <path>/ssh/known_hosts
```

## 1. 초기화

```
./demo.sh down
```

## 2. 파일, ssh 사본, 이미지 확인

```
grep -c SSH_DIR compose.yaml                                   # 2
grep -E 'WORKSTATION_IP|SSH_DIR|SSH_HOST' .env
sudo ls -la "$(sed -n 's/^SSH_DIR=//p' .env)"                  # drwx------ 1000, id_rsa 600, known_hosts non-empty
docker images | grep -E 'dimos-g1-demo|volo-g1-workstation'
docker compose -f compose.demo.yaml --profile workstation config --services   # tunnel dimos policy vlm
```

## 3. 컨테이너가 쓰는 그대로의 tunnel ssh 점검

```
docker compose -f compose.demo.yaml run --rm --entrypoint ssh tunnel -o BatchMode=yes unitree@192.168.0.223 true && echo tunnel-ssh-ok
```

"Host key verification failed": 마운트한 `known_hosts`에 pc2가 없거나 디렉터리를 읽을 수 없는 경우다(0단계 참조). "Permission denied (publickey)": 사본의 키 파일이 잘못되었다.

## 4. GPU 서버와 pane

```
./demo.sh up
```

policy와 vlm을 시작하고 tunnel과 dimos가 멈춰 있는지 확인한 뒤 tmux 세션 `g1-demo`를 연다.
`ws` 창은 서버 로그를 따라간다. `ready on port 5571`이 나올 때까지 기다린다(디스크가 식은 상태에서 약 14분).
세션이 이미 있으면 `up`은 거부한다. 해당 세션에 attach하거나 먼저 `demo.sh down`을 실행한다.

## 5. 223 창, pane 순서

- `ctrl`: pc2의 sudo 비밀번호, 시계 확인, guarded controller. stance가 될 때까지 기다린다.
- `planner`: idle planner 미리보기 후 시작한다. planner가 확인을 마치고 종료하면 같은 줄이 tunnel과 dimos를 올린다. 확인: `docker compose -f compose.demo.yaml ps tunnel`이 Up이고 계속 Up으로 유지된다.
- `log`: blueprint가 MCP tool 목록을 출력할 때까지 기다린다(약 1분).
- `test`: 자연스러운 초대 제스처 한 번과 그에 맞는 대사.
- `greeter`: 본 공연. Ctrl-C로 끝내며, 실행 중인 제스처는 마저 끝난다.

"SONIC is not in confirmed planner idle": controller가 tunnel을 통해 붙지 않았거나, planner pane이 완료되지 않았거나, test를 첫 1분 안에 실행한 경우다. 어느 쪽인지는 아래 명령으로 가린다.

```
docker compose -f compose.demo.yaml logs --tail 20 tunnel
docker compose -f compose.demo.yaml exec dimos python -c "from dimos.porcelain.dimos import Dimos; a=Dimos.connect(); s=a.SonicExecutionModule.get_status(); print({k: s[k] for k in ('state','subscriptions_ready','feedback_fresh','feedback_age_s','ready','error')}); f=a.SonicExecutionModule.get_feedback(); print(None if f is None else f.reference_guard); a.stop()"
```

`subscriptions_ready`가 false이거나 `feedback_fresh`가 false이면 tunnel 또는 controller 문제다. 둘 다 true인데 `planner_confirmed`가 false이거나 `armed`가 true이면 planner pane을 다시 한다(7단계의 note 참조).

"stream did not arm (tick deadline missed); control returned to the planner": blueprint 자체의 streaming loop(dimos 컨테이너 안)가 arming 중 100 ms를 넘게 멈췄고 세션이 스스로 중단되었다는 뜻이다. pc2는 planner idle에 머문다. 모든 journal 이벤트는 이 loop에서 fsync되며 journal은 `dimos-state` volume에 있다. policy 서버가 동시에 로딩 중인 HDD에 Docker data root가 있거나, GPU 서버를 시작하는 동안 CPU가 부족하면 둘 다 이 증상을 낸다. `ready on port 5571`이 뜨고 시스템이 조용해질 때까지 기다린 뒤 test pane에서 Enter를 다시 누른다. 유휴 상태에서도 반복되면 `docker info --format '{{.DockerRootDir}}'`, `cat /proc/loadavg`, `docker stats --no-stream`을 확인한다.

## 6. 222 창, pane 순서

- `T0`: :5555의 RealSense 카메라 서버. 계속 실행해 둔다.
- `T1`: planner hold 상태의 SONIC deploy. `Init Done`이 나올 때까지 기다린다.
- `T2` 전에 222에서 policy 서버를 warm-up한다(harness는 첫 요청에 10 s를 한 번만 주는데, cold 서버는 이를 맞추지 못한다). 서버와만 통신하며 로봇에는 아무것도 전달되지 않는다.

  ```
  ssh unitree@192.168.0.222 'cd ~/GR00T-WholeBodyControl-loop-20261026 && PYTHONPATH=$PWD ~/GR00T-WholeBodyControl-harness-20261022/venv/bin/python -c "import numpy as np, time; from gear_sonic.utils.inference.lerobot_sonic_policy import LeRobotSonicPolicyClient as C; c=C(\"<WORKSTATION_IP>\", 5571, 30000); t=time.monotonic(); a,m=c.get_action({\"lerobot\":{\"state\":np.zeros(28,np.float32),\"image\":np.zeros((480,640,3),np.uint8),\"task\":\"probe\"}}); print(\"warm\", round(time.monotonic()-t,2), \"s\", m)"'
  ```

  `warm <seconds> {...}`가 출력된다. 시간이 10 s를 한참 밑돌 때까지 반복한다.
- `T2`: `policy_host: <WORKSTATION_IP>`를 출력한 뒤 harness를 실행한다.
- `k`: T2가 subscribe하기를 기다렸다가 `k`를 한 번 보내고 상태를 출력한다. `controller_running: true`, `policy_ready: true`. 두 번 보내지 말 것. `k`는 토글이다.
- `rec`: telemetry recorder.
- `T3`: loop. "Policy prewarm unavailable": harness에 policy가 없거나(`policy_host` 오류, policy 서버 미준비) 카메라 프레임이 없다(T0). "upright_check: APIConnectionError": loop가 `--vlm-base-url`의 VLM에 닿지 못한다. 원인은 셋 중 하나다. `WORKSTATION_IP`를 설정하기 전에 연 pane이 옛 주소를 그대로 갖고 있는 경우, vlm 컨테이너가 아직 서비스 중이 아닌 경우(워크스테이션에서 `curl -s http://127.0.0.1:8301/v1/models`를 실행했을 때 `qwen3-vl-4b`가 나오면 서비스 중이다), 워크스테이션 방화벽이 로봇 네트워크의 8301과 5571을 막는 경우(222에서 `curl -s --max-time 5 http://<WORKSTATION_IP>:8301/v1/models`; `sudo ufw allow from 192.168.0.0/24 to any port 8301 proto tcp`, 5571도 동일).
- `T4`: verdict console. trial이 끝날 때까지 출력이 없다.

harness는 policy를 정확히 한 번만 prewarm한다. 첫 카메라 프레임에서 10 s deadline의 요청을 한 번 보내고 `policy_ready`는 그 harness가 살아 있는 동안 그 요청이 돌려준 값으로 고정된다.
따라서 그 시점에 문제(T0 없음, 잘못된 `policy_host`, 서버 로딩 중, cold 서버, 방화벽)가 하나라도 있으면 원인을 고친 뒤에도 `policy_ready: false`가 유지된다. 원인을 고치고 서버를 warm-up(위 참조)하고 T2를 재시작한 다음 `k`를 한 번 보낸다. policy 서버를 재시작해도 harness가 같은 식으로 무효가 된다.

## 7. 종료

```
docker compose -f compose.demo.yaml exec dimos dimos mcp call stop_arm   # wait for its tool update in the log pane
# 222 panes: Ctrl-C T3, rec, T2, T1, T0; 223 panes: Ctrl-C greeter, then the controller in ctrl
./demo.sh down
```

policy 서버만 내리려면 `docker compose -f compose.demo.yaml --profile workstation stop policy`를 실행한다(`up -d --no-build policy`로 다시 올린다).

데모 도중 pc2에서 무언가를 재시작하면, planner 스크립트에 pc2의 5556 포트가 비어 있어야 하는데 이 포트는 tunnel이 잡고 있다. `docker compose -f compose.demo.yaml stop tunnel dimos`를 실행한 뒤 planner pane을 다시 한다.

## 8. 알려진 문제 (2026-10-29 데모)

- 223: 제스처와 음성이 실행 도중 끊겼다. 둘 다 제스처마다 워크스테이션과 pc2 사이의 네트워크를 건넌다. tick은 ssh tunnel(`-R 5556`)을 통해 나가고 feedback은 같은 tunnel(`-L 5557`)로 돌아오며 reference가 오래되면 pc2의 guard가 planner로 해제하고 음성 한 줄마다 pc2로 ssh 명령을 보낸다. 링크가 약 100 ms 넘게 멈추면 동작이 끊기고 ssh가 멈추면 대사가 끊긴다. 미해결이다. 다음에는 먼저 측정하고(제스처 중 `ping -i 0.2 192.168.0.223`, 재전송 확인용 `ss -ti dst 192.168.0.223`, 워크스테이션이 Wi-Fi인지 여부), 워크스테이션을 유선 로봇 네트워크에 연결하거나 tick 소스를 pc2로 옮겨 링크에는 명령만 흐르게 한다.
- 222: 데모 공간과 학습 데이터 사이의 시각적 차이 때문에 불안정하다. 여기서는 범위 밖이다.

## 9. PC2에서 춤

녹화된 전신 춤(`unitree-g1-sonic-dance`)을 기본 SONIC deploy로 재생한다. 모든 것이 로봇의 PC2(224: `ssh pc2_1`)에서 돈다. 한 사람이 웹 페이지에서 Play를 누르고, PC2 터미널 앞의 사람이 SONIC 제어를 켜고(engage) 춤을 멈춘다. LLM 에이전트는 쓰지 않는다. 명령은 `~/dimos-dance` 안의 `docker/g1-demo/pc2-dance.sh`다. 워크스테이션에서 `pc2-dance.sh deploy [ssh-host]`로 복사한다. `PC2_DANCE_DIR`로 PC2 사용자 홈 아래의 디렉터리를 바꾼다.

224에서는 복사본이 `~/jihun/dimos-dance`이고 춤 키트가 `~/jihun/dance-kit`이다(배포: `PC2_DANCE_DIR=jihun/dimos-dance docker/g1-demo/pc2-dance.sh deploy pc2_1`). 키트에는 `motion/{bad_hit,catch_long,wave_x3}.npz`가 있고, `music`과 `music_helper`는 `~/dance/kit`을 가리키는 링크다. `~/dance/kit`과 행사용 deploy는 건드리지 않는다. `wave_x3`(인사 3회, `tool_make_wave_x3.py`)는 시험용 순한 동작이며 음악이 없다.

`_dex3` 동작(닫은 주먹, 속도 1.0에서만 검사함)은 `--sonicmotionplayer.hand-pose=fist`와 속도 1.0이 필요하다. 기본 손을 단 로봇에서도 마찬가지다. 아니면 Play는 거부되고 아무것도 시작되지 않는다.

규칙: SONIC 제어를 켜고 끄는 것은 사람만 한다(PC2 터미널에서 `engage`, `disengage`). 페이지에는 engage, disengage, 일시정지, 정지 버튼이 없다.

누가 무엇에 닿는가: 페이지(포트 7790)는 PC2의 모든 인터페이스에서 듣는다. 네트워크에서 페이지에 닿는 사람은 누구나 Play를 누를 수 있다. MCP(포트 9990: play, pause, return, stop)는 PC2의 loopback에서만 듣는다. 그래서 PC2의 셸만 MCP를 쓸 수 있고, 페이지는 PC2 안에서 Play를 MCP로 넘긴다. engage와 disengage는 MCP 도구가 아니다. 운영자가 PC2에서 DimOS RPC 버스로 실행한다.

`pc2-dance.sh deploy --local DIR`은 복사 단계만 로컬 디렉터리에 한다. 배포가 무엇을 보낼지 확인하는 용도다(추적 파일과, git이 무시하지 않는 미추적 파일).

그리터와 춤은 같이 돌릴 수 없다. 둘 다 PC2의 5556 포트를 reference 스트림에 쓴다. 그리터(`pc2-greeter.sh stop`)와 그 controller를 먼저 멈춘다.

실물 결과(224, 2026-12-14)와 남은 항목: fork 이슈 #44(<https://github.com/caisarl76/dimos/issues/44>).

### 시작

1. 터미널 1, 기본 deploy(`pc2-dance.sh run`도 이 명령을 출력한다). `Init Done`이 나올 때까지 기다린다.

   ```
   cd ~/GR00T-WholeBodyControl/gear_sonic_deploy && source scripts/setup_env.sh && export LD_PRELOAD="$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddsc.so:$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddscxx.so" && bash deploy.sh --cp policy/sonic_v1_1/model --obs-config policy/sonic_v1_1/observation_config.yaml --input-type zmq_manager --output-type zmq --zmq-host localhost real
   ```

2. 터미널 2: `~/dimos-dance/docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/dance/kit`.
   `Blueprint started`와 `Dance page serving`이 나올 때까지 기다린다. 224의 행사 설정(음량 100):

   ```
   cd ~/jihun/dimos-dance && docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/jihun/dance-kit --sonicmotionplayer.music-volume=100
   ```

3. 터미널 3: `pc2-dance.sh engage`. 로봇이 SONIC planner 아래에서 선다.
   기대 출력: `Engaged: sent 5/5, confirmed: the deploy reports planner control.`
4. 터미널 4, 첫 Play 전에: `pc2-dance.sh keys`(아래 키 콘솔). `READY: keys are live: p i q`가 나올 때까지 기다린다. 콘솔을 열어 두고, 춤을 멈추는 사람 앞에 둔다.
5. 네트워크의 아무 기기에서 `http://<pc2-ip>:7790/`을 연다(224: `http://192.168.0.224:7790/`). `Play <name>`을 누른다. 음악 파일이 없는 동작은 버튼에 `(no music)`이 붙고 음악 없이 재생된다. 음량 슬라이더는 다음 Play부터 적용된다. 음량은 로봇 스피커 자체의 설정이다. 춤이 끝나도 남고, 그리터의 음성도 이 음량으로 나온다.

`run`의 옵션(blueprint 이름 뒤에 쓴다. 대괄호는 기본값):

| 옵션 | 뜻 |
|---|---|
| `--sonicmotionplayer.kit-dir=DIR` | 춤 키트: `motion/*.npz`, `music/`, `music_helper/` [`~/dance/kit`] |
| `--sonicmotionplayer.reference-port=N` | deploy가 명령과 자세를 읽는 PUB, `tcp://*:N` [5556] |
| `--sonicmotionplayer.feedback-endpoint=URL` | deploy의 g1_debug feedback [`tcp://localhost:5557`] |
| `--sonicmotionplayer.music-volume=N` | 시작 시 스피커 음량, 0~100 [30]. 페이지의 음량 슬라이더가 다음 재생부터 바꾼다 |
| `--sonicdancepage.port=N` | 페이지 [7790] |
| `--mcpserver.port=N` | MCP. 페이지와 아래 명령이 쓴다 [9990] |

### 공연 루프 (PC2 터미널)

`pc2-dance.sh show <motion>[:<line>]...`은 공연 콘솔이다. `keys`(4단계)와 페이지(5단계) 대신 쓴다. 정지 키도 들어 있다. act 하나는 음성 멘트(`<lines-dir>/<line>.wav`, `g1_audio.py`가 끝까지 재생)와 그 뒤의 춤(음악 포함), 그리고 (`--after`가 있으면) 음악 없는 모션 하나다: 로봇이 박수에 화답한다. act는 처음부터 순서대로 반복된다. act는 `s`를 눌러야 시작한다. `t`(`--step`이 있을 때)는 걸음 모션 하나를 따로 시작한다. 콘솔은 engage, disengage를 하지 않고 5556 포트도 열지 않는다. 위의 순서대로 deploy, blueprint, `engage`를 먼저 실행한다.

```
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh show bad_hit:12_dance_bad catch_long:13_dance_catch kiss_shake:15_dance_kiss --after wave_hello_mirror --closing closing_talk:14_closing --act-s 65 --lines-dir ~/jihun/show-lines
```

224에서 공연은 춤과 별도의 폴더를 쓴다. 복사본은 `~/jihun/dimos-show`(배포: `PC2_DANCE_DIR=jihun/dimos-show docker/g1-demo/pc2-dance.sh deploy pc2_1`), 키트는 `~/jihun/show-kit`(`motion/`: 춤 3개, `wave_x3`, 아래의 팔 모션. `music`과 `music_helper`는 `~/dance/kit`을 가리키는 링크), 멘트는 `~/jihun/show-lines`다. 공연용 blueprint(터미널 2):

```
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/jihun/show-kit --sonicmotionplayer.music-volume=100 --sonicmotionplayer.walk-enabled=true --sonicdancepage.host=127.0.0.1
```

`--sonicdancepage.host=127.0.0.1`은 춤 페이지를 PC2 안에서만 열리게 한다. 이 옵션이 없으면 행사장 네트워크의 누구나 페이지에서 춤을 시작할 수 있다. 콘솔이 대기 중이고 사람이 로봇 옆에 있을 때도 마찬가지다.

`bad_hit`을 첫 번째로 둔다: 이 춤의 멘트(`12_dance_bad`)만 "안녕하세요"로 시작한다. 두 번째와 세 번째 춤의 멘트에는 없다(사용자, 2026-12-17).

모션의 시작: SONIC의 planner가 로봇을 세우는 자세는 kit의 시작 자세와 다르다. player는 deploy의 `g1_debug`(`body_q`)에서 로봇의 관절 값을 읽고, 모션 전 2 s 유지 구간 동안 명령 자세를 측정한 자세에서 시작 자세로 옮긴다(부드럽게, 1.3 s, 모션 0.3 s 전에 끝남). 로그의 `Start pose: blend from the measured joints` 줄에 가장 큰 관절 차이가 나온다. `body_q`를 한 번도 보내지 않는 deploy이거나(로그: `Start pose: commanded at once, no blend`) `--sonicmotionplayer.enter-blend=false`이면(로그 없음) 예전처럼 시작 자세를 바로 명령한다. 측정한 관절 하나가 시작 자세에서 1.0 rad보다 멀거나, `body_q`를 보내던 deploy가 0.5 s 넘게 보내지 않으면 재생을 거부한다(`Cannot play ...: a measured joint is ... rad from the start pose`, `The SONIC deploy stopped reporting the joint positions`): 로봇이 planner가 세운 자세로 서 있지 않거나 feedback이 예상과 다르다는 뜻이다. 먼저 `cd ~/jihun/dimos-show && .venv/bin/python ~/jihun/show-kit/check_start_pose.py`로 확인한다(읽기 전용: 측정한 관절 값과 시작 자세를 나란히 출력한다).

act 하나는 `bad_hit`이나 `catch_long`이면 약 57 s, `kiss_shake`(37.2 s, 가장 긴 춤)이면 약 62 s 걸린다. 그래서 `--act-s 65`다. 300 s 동안 공연은 act 5개를 한다.

`wave_hello_mirror`(양손을 들고 관객에게 흔든다)와 `closing_talk`은 kit에 있는 팔 모션이다. 그리터 모션과 함께 만든다(아래). `ovation`(양손을 머리 옆으로 든다)은 `--after`에 쓸 수 있는 예비 모션이다.

| 키 | 동작 |
|---|---|
| `s` | 시작, 또는 다음 act부터 계속 |
| `w` | 대기: 지금 춤을 끝까지 춘 뒤 새로 시작하지 않는다(`--after` 모션도 하지 않는다). 로봇은 SONIC planner 아래에서 선다 |
| `e` | 공연 종료: 지금 춤을 끝까지 춘 뒤 `--closing` 모션을 재생하고 그 멘트를 들려준다. 그 뒤 콘솔은 `THE SHOW IS OVER`를 출력하고 대기한다. 루프가 대기 중일 때의 `e`는 마무리를 바로 재생한다. 공연을 끝내는 동안 `s`와 두 번째 `e`는 아무것도 하지 않는다. `w`, `p`, `i`는 종료를 취소한다. SONIC은 계속 로봇을 세우고 있다: SONIC은 운영자만 끈다(deploy 터미널의 `O`) |
| `p` | 키 콘솔과 같은 `pause_motion`. 그 뒤 루프는 `s`를 기다린다 |
| `i` | 키 콘솔과 같은 `stop_motion`. 그 뒤 루프는 `s`를 기다린다 |
| `8` `2` `4` `6` | 앞으로 걷기, 뒤로 걷기, 왼쪽으로 돌기, 오른쪽으로 돌기. 루프가 대기 중일 때만, 그리고 blueprint를 `--sonicmotionplayer.walk-enabled=true`로 실행했을 때만 동작한다. 키는 스위치다: 짧게 한 번 누르면 걷기 시작하고(0.40 m/s, 0.20 rad/s), 같은 키(또는 보행 키가 아닌 아무 키)를 다시 누르면 멈추고, 다른 보행 키를 누르면 방향이 바뀐다. 키를 누르고 있지 않는다: 누르고 있거나 빠르게 여러 번 누르면 보행이 멈춘다. 새 보행은 마지막 보행 키에서 1 s가 지난 뒤에만 시작한다. 보행은 `--walk-max-s`(5 s) 뒤에 스스로 멈춘다. 계속하려면 키를 다시 누른다 |
| `5` 또는 SPACE | 바로 선다(보행 정지) |
| `t` | `--step`이 있을 때(`event` 명령에 들어 있다): 제자리걸음 모션을 한 번 재생한다. 음악과 멘트는 없다. 루프가 대기 중이면 바로, 아니면 재생 중인 act가 끝난 뒤에 한다. 그 뒤 루프는 하던 대로 간다. 누를 때마다 `--step`의 다음 모션을 재생한다(`step_in_place`, 그다음 좌우 반전). 누른 횟수만큼 재생한다: 두 번 누르면 두 번 걷는다. 아직 시작하지 않은 제자리걸음은 `w`, `p`, `i`, `e`로(`--greeter`가 있으면 `d`, `g`로도) 취소된다. READY 전에 누른 `t`와 직전 `t`에서 1 s 안에 온 `t`(누르고 있는 키)는 버린다. `--sync`에서는 player가 콘솔을 확인하기 전까지 `t`를 거부한다. 제자리걸음이 요청되었거나 재생 중일 때는 보행 키를 거부한다 |
| `d` `g` | `--greeter`가 있을 때(`event` 명령): 춤(`d`) 또는 그리터 act(`g`)를 고른다. 재생 중인 act는 끝까지 가고 `--after` 모션은 하지 않으며 새로 시작하는 것은 없다. 그 뒤 `s`가 고른 쪽을 첫 act부터 시작한다 |
| `q` 또는 Ctrl-C | 콘솔만 닫는다. 재생 중인 춤은 끝까지 간다 |

루프는 다음 경우에도 대기한다(`WAITING (<이유>); s goes on` 출력): 춤이 시작되지 않을 때, 춤이 끝까지 재생되지 않았거나 결과에 `control returned to SONIC's planner`가 없을 때(실패, 그리고 `i`로 멈춘 경우도 포함), 120 s 안에 종료 알림이 없을 때, MCP 스트림이 끊겼을 때, 공연 시간이 끝났을 때. `p` 뒤에는 `s`보다 `i`를 먼저 누른다. `i` 뒤에는 `WAITING (... stopped at ...)` 줄을 기다린 뒤 `s`를 누른다. 춤 도중의 `w` 다음 `s`: 공연은 `--after` 모션 없이 다음 act로 계속된다. 이유에 engage를 다시 하라는 말이 있으면 `pc2-dance.sh engage`를 실행한 뒤 `s`를 누른다. 음성 멘트가 실패하면 그 내용을 출력하고 춤은 그대로 춘다. 멘트 도중의 `w`: 춤을 시작하지 않고, `s` 뒤에 같은 act를 다시 한다.

| 옵션 | 뜻 [기본값] |
|---|---|
| `--duration-s N` | 첫 `s`부터의 공연 시간. 대기 시간도 포함한다 [300]. 끝난 뒤의 `s`는 새 공연을 시작한다 |
| `--act-s N` | 공연 시간이 이만큼 남아 있을 때만 act를 시작한다. 그래서 공연이 시간을 넘지 않는다 [50]. 가장 긴 멘트 + 춤 + `--after` 모션의 길이로 정한다 |
| `--after MOTION` | 깨끗하게 끝난 act마다 그 뒤에 음악 없이 재생하는 모션. `w`, `p`, `i`, `e` 뒤에는 하지 않는다 [없음] |
| `--closing MOTION[:LINE]` | `e` 키의 모션과 멘트 [없음: `e`는 공연만 끝낸다] |
| `--closing-delay-s N` | 마무리 멘트는 모션이 수락된 뒤 이만큼 지나서 시작한다 [1.5] |
| `--walk-max-s N` | `8` `2` `4` `6`으로 켠 보행은 이 시간이 지나면 스스로 멈춘다. 0 초과 30 이하 [5] |
| `--lines-dir DIR` | 16 kHz 모노 wav가 있는 폴더 [`~/lines`] |
| `--voice-command CMD` | 로봇의 재생 명령 [`~/miniconda3/envs/unitree/bin/python ~/g1_audio.py`] |
| `--voice-volume N` | 0~100 [100] |
| `--port N` | 127.0.0.1의 MCP 포트 [9990] |

보행(`walk-enabled`): blueprint를 `--sonicmotionplayer.walk-enabled=true`로 시작한다. 공연, 그리터 act, 보행을 같은 blueprint로 한다: 보행 때문에 다시 시작할 필요가 없다(첫 보행 키 전까지는 옵션 없이 실행할 때와 같은 바이트를 보낸다). 보행 키를 쓸 때는 `walk-burst-s`를 주지 않는다: burst가 0.4 s보다 짧으면 로봇이 출발과 정지를 반복해서 걷지 못한다(224에서 0.1 s로 확인). 이때 콘솔이 보행을 끝내고 이유를 출력한다. 보행 키의 응답에 속도가 나온다(`Walking forward at 0.4 m/s for up to 0.8 s`). 춤이 재생 중일 때, `engage` 전, 직전 춤이 깨끗하게 끝나지 않았을 때, deploy feedback에 heading이 없을 때는 보행을 거부한다. 로봇이 걷는 동안과 그 뒤 2 s 동안은 춤(과 `disengage`)을 거부한다. `s`는 먼저 로봇을 세운다. engage나 춤 뒤 첫 보행 키를 누르기 전까지 blueprint는 `walk-enabled` 없이 실행할 때와 같은 바이트를 보낸다. 보행 뒤에는 다음 춤이나 engage까지 로봇이 멈춘 순간의 heading을 유지한다. 로봇의 heading이 planner의 기준 heading에서 0.3 rad보다 멀면 첫 보행을 거부한다(`--sonicmotionplayer.walk-heading-tol`). 보행이 켜져 있는 동안 콘솔은 0.2 s마다 walk 호출을 다시 보내고, 호출 하나는 0.8 s 동안만 유효하며 `--walk-max-s`를 넘지 않는다(정지 호출이 사라져도 player가 이 제한을 지킨다). 앞 호출이 끝난 뒤에 온 반복 호출은 거부되므로, 응답이 느리면 보행이 끝난다. 그래서 걷는 중에 콘솔이나 blueprint가 죽으면 로봇은 1 s 안에 선다. blueprint가 스스로 보행을 끝내면(engage, deploy가 planner 제어에서 벗어남, 안전 검사) 콘솔의 반복 호출은 거부되고 콘솔이 이유를 출력한다. 키를 다시 누른다. 콘솔은 PC2에서 돌기 때문에 ssh 연결이 멈춰도 콘솔은 멈추지 않는다. 그때는 `--walk-max-s`에서 보행이 끝난다. 속도는 `--sonicmotionplayer.walk-speed`이다(0.10~0.40 m/s, 기본 0.40: 행사 뒤 사용자 결정(2026-12-23). 행사 때는 0.30이었다. `sonic_navigation`이 222에서 확인한 범위는 0.10~0.20이다). 속도는 명령하는 값이고 잰 값이 아니다. 한 번 걷는 거리 전체를 가는 방향으로(뒤로 걸을 때는 뒤쪽도) 비워 둔다: 0.40 m/s로 `--walk-max-s` 5 s면 2.0 m(2 s면 0.8 m)이고 정지 거리(0.40에서 아직 재지 않음)가 더해지므로 3 m 이상이다. 운영자는 키로 더 일찍 세울 수 있지만, ssh 연결이 멈추면 세울 수 없다. `docs/superpowers/specs/2026-12-16-g1-224-show-design.md`의 하드웨어 시험 순서를 따른다. 222는 키 콘솔에서 걷는다: `pc2-dance.sh keys --walk-max-s 2`, 같은 키 8 2 4 6 5 SPACE(동작 중에는 안 됨. READY 전에 누른 보행 키는 버린다. 콘솔을 끄면 보행을 멈추고 정지 응답을 기다린다), blueprint에는 `--sonicmotionplayer.walk-enabled=true`(첫 단계: blueprint에 `--sonicmotionplayer.walk-burst-s=0.1 --sonicmotionplayer.walk-speed=0.10`, 콘솔에 `--walk-max-s 0.1`: 한 번 누르면 0.1 s 한 번만 움직인다).

행사를 콘솔 하나로(224): 춤과 그리터 act를 이 페이지의 두 명령과 같은 설정으로 실행한다. `d`나 `g`로 고르고 `s`로 시작한다. 그리터 act에는 시간 제한이 없다: `w`, `d`, `e`를 누를 때까지 계속한다(여기서 `e`는 마무리 없이 루프만 끝낸다). 새 공연은 항상 첫 act(`bad_hit`)부터 시작한다: 공연 시간이 끝난 뒤, `e` 뒤, `d`나 `g` 뒤. `w` 뒤의 `s`는 다음 act로 이어 간다. 뒤에 `show`의 옵션을 붙일 수 있다(예: `--walk-max-s 3`). `SHOW_LINES_DIR`로 다른 멘트 폴더를 지정한다.

```
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh event
```

터미널 4개를 한 번에(224): tmux 창 하나에 칸 4개가 열리고, 칸마다 명령이 입력만 되어 있다(실행되지 않음). 다른 tmux 안이 아니라 일반 터미널에서 실행한다(tmux 안에서는 거부한다). 다음 순서로 Enter를 누르고 매번 기다린다: 1 SONIC deploy, `Init Done`을 기다린다. 2 blueprint, `Dance page serving`과 `Blueprint started`를 둘 다 기다린다. 3 engage, `confirmed: the deploy reports planner control`을 기다린다. 4 행사 콘솔, `READY: keys are live`를 기다린다. 옵션은 행사 콘솔로 전달된다. `KEYS GO HERE`가 있는 칸이 키를 받는다. 마우스 클릭이나 Ctrl-b와 방향키로 다른 칸을 고른다. 마우스는 그 밖의 일을 하지 않는다. 지난 줄을 보려면 Ctrl-b `[`를 누르고 Page Up과 Page Down을 쓴다. 그동안 제목에 키가 동작하지 않는다고 나오고, `q`로 끝낸다. `q`는 제목에 그 안내가 있을 때만 누른다: 안내가 없을 때 4번 칸에서 누르면 콘솔이 닫힌다.

```
~/jihun/dimos-show/docker/g1-demo/pc2-dance.sh tmux --walk-max-s 2
```

ssh 연결이 끊겨도 네 칸은 계속 돌고, 공연이나 그리터 루프도 계속된다. 연결이 멈춘 동안 누른 키는 사라지거나 늦게 도착할 수 있다.

- 로봇 옆의 사람이 로봇을 지켜보고 Unitree 리모컨을 든다. 연결 없이 쓸 수 있는 정지 수단은 리모컨뿐이다.
- 화면이 멈춘 동안 보행 키를 다시 누르지 않는다. 보행은 `--walk-max-s`에서 끝난다. 늦게 도착한 보행 키는 새 보행을 시작할 수 있다.
- 다시 접속해서 같은 명령을 실행한다. 같은 칸들로 돌아가고 다른 접속은 끊기므로 한 사람만 키를 쓴다. 첫 키를 누르기 전에 로봇을 보고, 4번 칸에 `KEYS GO HERE`가 있는지 확인한다. `i`는 춤을 멈추고 `w`는 루프를 대기시킨다.

Ctrl-b `d`는 세션을 켜 둔 채 나온다. deploy가 도는 동안 세션을 종료하거나 1번 칸을 닫지 않는다: deploy가 끝나고 로봇의 관절이 힘을 잃는다. 로봇을 받친 뒤 1번 칸에서 `O`로 끈다.

제자리걸음(`t`): SONIC으로 오래 서 있는 로봇은 발목 모터가 뜨거워진다. 제자리걸음 모션은 10 s 동안 발을 움직인다. 파일 두 개를 kit에 한 번 복사한다: `cp dimos/robot/unitree/g1/gestures/step/*.npz <kit>/motion/` (224: `~/jihun/show-kit/motion/`). 파일이 없으면 `t`는 `Unknown motion`을 답하고 루프는 `s`를 기다린다. 지금은 사람이 몇 분마다 `t`를 누른다. 저절로 눌리지 않는다. MuJoCo 시뮬레이션에서만 확인했다(2026-12-22: 넘어지지 않음, 실제 발 들림 약 45 mm). 로봇에서 처음 돌릴 때는 blueprint에 `--sonicmotionplayer.speed=0.5`를 주고 사람이 로봇 옆에 있는다. 시뮬레이션에서는 한 번 재생에 로봇이 앞으로 약 6 cm 가고 약 6도 돈다. 좌우 반전은 옆 방향만 상쇄한다. 여러 번 재생한 뒤 로봇의 위치를 보고 보행 키로 되돌린다. Dex3 로봇(222)은 blueprint를 `--sonicmotionplayer.hand-pose=fist`로 실행한다.

그리터 act만 따로(음악 없음, 동작과 함께 멘트, 사이클마다 새 무작위 순서, 3 s 휴식). 모션은 `python -m dimos.robot.unitree.g1.tool_make_greeter_motions <kit>/motion --scene <scene_43dof.xml>`로 만든다:

```
docker/g1-demo/pc2-dance.sh show --no-music --line-with-dance --shuffle --gap-s 3 greet_invite:06_invite greet_take:07_take greet_entrance:10_entrance greet_wave:16_wave_aix --lines-dir ~/jihun/show-lines
```

| 옵션 | 뜻 [기본값] |
|---|---|
| `--no-music` | 음악 없이 모션을 재생한다 |
| `--line-with-dance` | 멘트를 모션 전이 아니라 모션이 접수된 때 시작한다(`--no-music`과 같이 쓴다) |
| `--line-delay-s N` | `--line-with-dance`일 때: 모션 접수 뒤 이만큼 기다린다 [0] |
| `--shuffle` | 사이클마다 새 무작위 순서. 같은 act를 연달아 하지 않는다 |
| `--gap-s N` | act 뒤의 휴식 [0] |
| `--greeter ACT...` | `g` 키로 고르는 두 번째 act 묶음. 위 그리터 명령과 같은 방식으로 재생하고 시간 제한이 없다. 춤 목록 뒤에 적는다 |
| `--greeter-gap-s N` | 그리터 act 뒤의 휴식 [3] |

224에서 실행했고 사용자가 확인했다(2026-12-17): 공연, 그리터 act, 보행, `event` 콘솔. 재지 않은 것: 5분 공연 전체의 길이, 보행의 정지 거리, 걷는 중에 콘솔이 죽는 경우.

### 정지 (PC2 터미널)

권장: 키 콘솔 `pc2-dance.sh keys`(MCP가 다른 포트면 `--port N`). 키 하나만 누르고 Enter는 필요 없다. 데모의 정지 키는 `p`와 `i`다. 콘솔은 먼저 터미널을 키 모드로 바꾸고, 살아 있는 키를 출력한다(`READY: keys are live: p i q`). 시작 중에 누른 키는 보관했다가 한 번 보낸다.

속도. 워크스테이션에서 가짜 deploy로 잰 값(`p` 5회): 키를 누른 뒤 모듈이 요청을 적용하기까지 13~58 ms. 아래의 일회성 명령은 먼저 Python CLI를 띄우므로 약 0.8 s가 더 든다. 이 값은 몸이 멈추는 시간이 아니다. 가짜 deploy에서, 재생기가 보내는 자세가 정지 자세에 닿기까지 요청 뒤 약 0.3 s 걸렸다(두 발이 나란한 지점이 가까울 때). catch_long의 최악 지점에서는 약 2.1 s 걸렸다(`p`, `i` 모두). 몸 자체의 정지 시간은 재지 않았다. 224 실물(2026-12-14, 6회 재생): `i` 키부터 로그의 `control returned to SONIC's planner`까지 3.4 s 걸렸다(감속, 시작 자세 복귀, 유지, planner 확인 포함). 두 tick 사이의 최대 간격은 21~24 ms였다.

| 키 | 도구 | 로봇의 동작 |
|---|---|---|
| `p` | `pause_motion` | 두 발이 나란한 지점에서 감속해 멈추고 그 자세를 유지한다 |
| `i` | `stop_motion` | 두 발이 나란한 지점에서 감속해 멈추고(또는 일시정지에서 나와), 시작 자세로 돌아간 뒤 planner로 넘긴다 |
| `f` 또는 SPACE | `freeze_motion` | 기본으로 꺼져 있다. `pc2-dance.sh keys --enable-freeze`일 때만 동작한다: 발 위치를 기다리지 않고 바로 감속하고, 천천히 시작 자세로 돌아간다. 실물 검증 전이다. 플래그가 없으면 아무것도 보내지 않고 그렇다고 출력한다. |
| `q` 또는 Ctrl-C | 없음 | 콘솔만 닫는다. 재생 중인 춤은 계속된다 |

키마다 콘솔은 한 줄을 출력한다: 시각, 키, 도구, 응답, 왕복 시간. 이전 호출이 응답을 기다리는 중에 누른 키도 바로 따로 나간다. 실패한 호출은 반드시 출력된다. `NOT SENT`는 연결 자체가 안 된 경우뿐이다(요청이 나가지 않았다. blueprint가 돌고 있는가?). 다른 실패는 모두 `NO REPLY: it may or may not have been applied - press the key again`을 출력한다. 어떤 키도 재생, engage, disengage를 하지 않는다.

이 키들과 아래 명령은 비상 정지가 아니다. 모터 제어를 끊지 않으며 SONIC은 계속 로봇의 균형을 잡는다. 평소의 하드웨어 안전 조치는 그대로 유지한다.

같은 동작의 일회성 명령:

- `pc2-dance.sh pause`: 두 발이 나란한 지점에서 감속해 멈추고 그 자세를 유지한다.
- `pc2-dance.sh return`: 감속해 멈추고(또는 일시정지에서 나와), 2 s에 걸쳐 시작 자세로 돌아가 1 s 유지한 뒤 planner 명령 5개를 보낸다. SONIC planner가 로봇을 세운다.
- `pc2-dance.sh freeze`: `--enable-freeze`를 준 콘솔의 `f`와 같다. 실물 검증 전이다.
- `pc2-dance.sh play <name> [--no-music]`: 페이지 없이 Play.
- `pc2-dance.sh stop`: `return`을 하고 춤이 끝나기를 기다린 뒤 blueprint를 멈춘다. SONIC은 planner 상태로 켜져 있다. `dimos stop`이나 Ctrl-C만으로도 재생 중인 춤을 안전하게 끝내지만, 10 s 종료 예산 안에서 한다. 224에서 `wave_x3` 도중 Ctrl-C로 planner idle 복귀를 확인했다(2026-12-14).
- `pc2-dance.sh disengage`: SONIC 제어를 끈다. 춤이 재생 중이면 거부한다.

페이지와 `play`는 춤이 시작되었다는 것만 알려 준다. 각 춤의 결과는 로그에 있다: `.venv/bin/dimos log -f`, `Motion result` 줄.

### 응답

| 응답 | 뜻 |
|---|---|
| `play_motion started; ...` | 2 s 동안 로봇이 서 있던 자세에서 춤의 시작 자세로 옮겨 간 뒤(측정한 관절 값에서 시작하는 블렌드, 아래 참조) 재생한다 |
| `SONIC control is not engaged ...` | 먼저 `engage`를 실행한다 |
| `... the operator must engage again. Nothing started.` | 직전 춤이 깨끗하게 확인되며 끝나지 않았거나 deploy가 재시작되었다: `engage`를 실행한다 |
| `No fresh feedback from the SONIC deploy (...)` | (Play) 기본 deploy가 돌지 않거나 feedback을 보내지 않는다. `engage`는 feedback이 필요 없다: deploy는 첫 start 명령 전까지 아무것도 보내지 않는다 |
| `No music file ...` | 이 동작에는 음악 파일이 없다. 페이지에서는 버튼에 `(no music)`이 붙고 음악 없이 재생된다. 터미널에서는 `play <name> --no-music`을 쓴다 |
| `A motion is paused; use stop_motion first.` | 먼저 `return`을 실행한다 |
| `play_motion is already running (<name>)` | 한 번에 춤 하나만 |
| `pause requested; slowing to a level-feet stop near X s. ...` | 일시정지 접수, 아직 감속 중. X는 멈춰 있을 동작 시각 |
| `paused at X s; holding this pose until stop_motion` | 멈췄다: 동작 시각 X의 자세를 유지한다 |
| `the motion reached its end; returning to the start pose (not paused)` | 동작 끝이 먼저 왔다: 춤을 다 춘 때처럼 시작 자세로 돌아간다 |
| `Not playing yet (the robot holds the start pose); nothing paused.` | 대신 `return`을 쓴다 |
| `stopping at X s; ...` / `returning from the pause at X s; ...` | 복귀 접수 |
| `already ending; ...` | 이미 복귀 중이다 |
| `No motion is running.` | 멈추거나 복귀할 춤이 없다 |
| `... not processed: the transmit thread is not responding ...` | 모듈이 멈췄다: 기본 deploy 자체의 수단으로 로봇을 멈춘다 |
| `Engaged again (<why>): sent 5/5, confirmed ...` | engage가 planner 명령을 다시 보냈다 |
| `Engaged: sent 5/5, not confirmed ...` | deploy가 1 s 안에 planner 제어를 알리지 않았다: 터미널 1을 확인하고 다시 engage한다 |

로그의 `Motion result`: 먼저 춤이 어떻게 끝났는지가 나온다(`<name> finished`, `stopped at X s`, `paused at X s, then stopped`, `stopped before the motion started`, `freeze at X s`, `paused at X s, then freeze`, `failed: ...`). 문제가 있었으면 그 뒤에 설명이 붙는다. 그다음 `control returned to SONIC's planner`(planner 복귀 확인) 또는 `planner return requested, not confirmed`, 그리고 두 tick 사이의 최대 간격이 나온다.

실행 중 오류가 없고 planner 복귀가 확인되면 다음 Play가 가능하다. 오류가 기록되었거나(`failed: ...`, 또는 `start-pose return ...`, `deploy feedback was lost`, `shutdown deadline` 같은 설명) 복귀가 확인되지 않았으면, 다음 Play 전에 `engage`를 다시 실행한다. 같은 줄에 `control returned to SONIC's planner`가 있어도 마찬가지다.

### 알려진 한계

- 자세 전송이 한 번 실패하면 춤이 끝난다. 로봇은 마지막으로 보낸 자세에서 시작 자세로 돌아가고, planner가 이어받는다(결과에 `failed: ...`).
- deploy가 잃어버린 planner 명령은 모듈이 다시 보내지 않는다. 결과에 `not confirmed`가 나오고, 운영자의 `engage`가 다시 보낸다.
- 50 Hz 루프가 늦어진 뒤에는 따라잡으려고 춤을 빠르게 하지 않는다. 그때부터 음악보다 늦게 간다.
