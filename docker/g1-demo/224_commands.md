# 224 실행 명령

224 터미널 4개(`ssh pc2_1`)에서 순서대로 실행한다. 코드 블록을 그대로 복사해서 붙여 넣는다. 자세한 설명: `RUNBOOK.ko.md`의 "공연 루프".

## 한 번에 준비하기 (tmux)

```bash
ssh -t pc2_1 '~/jihun/dimos-show/docker/g1-demo/pc2-dance.sh tmux --walk-max-s 2'
```

칸 4개에 아래 터미널 1~4의 명령이 입력만 되어 있다. 순서대로 Enter를 누르고 매번 기다린다: 1번 `Init Done`, 2번 `Dance page serving`과 `Blueprint started` 둘 다, 3번 `confirmed: the deploy reports planner control`(`not confirmed`이면 멈춘다), 4번 `READY`.

- 일반 터미널에서 실행한다(다른 tmux 안에서는 거부한다). `--walk-max-s 2`는 보행 자동 정지 시간이다. 빼면 5초다.
- 칸 이동: 마우스 클릭, 또는 Ctrl-b와 방향키. 제목에 `KEYS GO HERE`가 있는 칸이 키를 받는다.
- 지난 줄 보기: Ctrl-b `[`, 그다음 Page Up과 Page Down. 그동안 키가 동작하지 않는다고 제목에 나온다. 그때만 `q`로 끝낸다(안내가 없을 때 4번 칸에서 `q`를 누르면 콘솔이 닫힌다).
- ssh가 끊겨도 네 칸과 공연은 계속 돈다. 같은 명령을 다시 실행하면 그 화면으로 돌아간다. 화면이 멈춘 동안 보행 키를 다시 누르지 않는다(늦게 도착해 새로 걸을 수 있다). 그동안의 정지 수단은 리모컨이다.
- 세션을 켜 둔 채 나오기: Ctrl-b `d`.
- deploy가 도는 동안 tmux 세션이나 1번 칸을 닫지 않는다. 로봇의 관절이 힘을 잃는다.

## 터미널 1: SONIC deploy (직접 시작)

```bash
cd ~/GR00T-WholeBodyControl/gear_sonic_deploy && source scripts/setup_env.sh && export LD_PRELOAD="$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddsc.so:$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddscxx.so" && bash deploy.sh --cp policy/sonic_v1_1/model --obs-config policy/sonic_v1_1/observation_config.yaml --input-type zmq_manager --output-type zmq --zmq-host localhost real
```

`Init Done`이 나올 때까지 기다린다. SONIC은 이 터미널에서 `O`로만 끈다. 끄면 관절이 힘을 잃으므로 먼저 로봇을 받친다.

## 터미널 2: blueprint (춤, 그리터, 보행을 모두 처리)

```bash
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/jihun/show-kit --sonicmotionplayer.music-volume=100 --sonicmotionplayer.walk-enabled=true --sonicdancepage.host=127.0.0.1
```

마지막 옵션은 춤 페이지를 224 안에서만 열리게 한다. 없으면 같은 네트워크의 누구나 춤을 시작할 수 있다.

## 터미널 3: engage (터미널 1이나 2를 다시 시작할 때마다)

```bash
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh engage
```

`confirmed: the deploy reports planner control`이 나와야 한다.

## 터미널 4: 행사 콘솔

```bash
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh event
```

| 키 | 동작 |
|---|---|
| `d` / `g` | 공연 / 그리터 선택. 지금 동작은 끝까지 하고 대기한다 |
| `s` | 고른 쪽을 시작하거나 이어 간다 |
| `w` | 지금 동작을 마치고 대기 |
| `e` | 지금 동작을 마치고 종료. 공연은 마무리 멘트와 동작을 한다 |
| `i` | 바로 멈추고 시작 자세로 돌아간다 |
| `p` | 일시정지. 다음에는 `i`를 누른 뒤 `s` |
| `8` `2` `4` `6` | 앞, 뒤, 왼쪽 돌기, 오른쪽 돌기. 대기 중일 때만. 짧게 한 번 누르면 걷고 5초 뒤 스스로 멈춘다. 가는 방향으로 2.5 m 이상 비워 둔다 |
| `5`, SPACE, 같은 키 | 보행 정지 |
| `q` | 콘솔만 닫는다 |

춤을 시작하고 처음 2초는 `p`로 멈추지 않는다. 이때는 `i`를 누른다.

## 끝낼 때 (터미널 3)

```bash
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh stop
```

그 뒤 로봇을 받치고 터미널 1에서 `O`를 누른다.

## 그 밖의 명령 (새 터미널, `ssh pc2_1`)

지금 춤만 멈추기. 콘솔에 키를 누를 수 없을 때 쓴다. 콘솔은 다음 춤을 시작하지 않고 대기한다.

```bash
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh return
```

춤 결과와 보행이 끝난 이유 보기:

```bash
grep -hE "Motion result|Walk ended" $(ls -td ~/.local/state/dimos/logs/*sonic-dance*/ | head -1)main.jsonl | cut -c1-200
```

음량: 음악은 터미널 2의 `music-volume`(0~100)을 바꿔 다시 시작하고 `engage`한다. 멘트는 터미널 4 명령 끝에 `--voice-volume 80`처럼 붙인다(기본 100).

걷는 중 콘솔이 죽는 경우 시험(주변을 비운 뒤, `8`로 걷는 동안 실행). 로봇은 1초 안에 서야 한다. 그 뒤 터미널 4에 `reset`을 입력하고 콘솔을 다시 연다.

```bash
pkill -9 -f sonic_show
```
