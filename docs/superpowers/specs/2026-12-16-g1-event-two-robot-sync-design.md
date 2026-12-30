# 12/23 행사: 224 + 222 동기 춤 (단순 동기 시작) 설계안

상태: 3판. 2판 조건부 승인(12/16), 리뷰 R5-R10 반영. 작성 2026-12-16, issue #48 세션. 행사 전용이며 #48 정식 fleet 통합(dimos host, Host
container, PC2 워치독 W-b)과 분리한다. 구현, commit, SSH, 하드웨어는 승인 전에 하지 않는다.

## 1. 목표와 범위
- 224와 222가 같은 노래에 맞춰 같은 시각에 춤을 시작한다. 음악은 224에서만 나온다.
- 시작 시각 차이: 목표 20 ms, 허용 50 ms. 50 ms 초과는 기준 미달, 측정 불확실성이 커서 판단할 수 없으면 "판정 불가".
- **한 대가 멈추면 다른 한 대도 멈춘다**(사용자 결정 12/16).
- 222는 춤을 마친 뒤 같은 deploy에서 물병 전달로 넘어간다(5.1, 오프라인 확인 통과: `docs/artifacts/g1_fleet_motion_20261214/aix1223/`).
- 224는 행사 내내 **player 하나**로 공연 루프, 보행, 단독 춤, 2대 동기 춤, greeter를 한다. 행사 중 player 교체는 피한다(리뷰어 결정 ③).
- 범위 밖: dimos host, Host container, PC2 워치독, 자동 5556 handoff, #48 D2-B 후속(행사 뒤).

## 2. 주어진 조건 (사용자 답, 12/16)
| 항목 | 값 |
|---|---|
| 네트워크 | 두 로봇 모두 Wi-Fi |
| 222 PC2 | 춤 player 환경이 없다. 새로 설치해야 한다 |
| 224 행사 deploy | GR00T a9d20b2 + 로컬 패치 (224 공연 세션 답, 12/16). 로컬 패치 내용은 확인 필요 |
| 222 deploy | 물병 deploy `~/GR00T-WholeBodyControl-deploy-20261027` (native e182107) |
| chrony | 행사장 사용 가능 여부 미확인 |
| 224 기존 행사 설정 | 바꾸지 않는다. 기능은 새 폴더로 추가 |
| SONIC 종료 | deploy 터미널의 'O'로만 |

## 3. 접근 방법
| | A. #48 Executor 동기 코드 재사용 + 얇은 행사 연결 (권장) | B. 시작 시각만 맞추는 최소 구현 | C. #48 fleet 그대로 (dimos host) |
|---|---|---|---|
| 내용 | 각 PC2: 단일 로봇 player(기존 SonicMotionPlayer) + LAN용 작은 HTTP endpoint. 워크스테이션: 행사용 coordinator 스크립트 | 각 PC2에 "T에 재생" 명령만 보냄. 시작 뒤는 각자 독립 | Host container, 워크스테이션 dimos root |
| 한 대 정지 → 둘 다 정지 | 됨 (keepalive lease + coordinator의 정지 전파, C3/C4에서 시험) | 안 됨 (요구사항 불충족) | 됨 |
| 이미 시험한 코드 | SyncSlot, prepare/commit/cancel/keepalive, 조건 비교, 정지 판단 규칙 | 거의 새로 작성 | 전부. 단 S5 전, PC2 실행 미검증 |
| 행사 전 위험 | 중간 (새 endpoint, 222 설치) | 낮음, 하지만 요구사항 불충족 | 높음 (Host runtime, release, S5 의존) |

B는 "한 대가 멈추면 같이 멈춤"을 만족하지 못하고, C는 리뷰어가 행사와 분리하라고 했다. **A를 권장한다.**

## 4. 설계 (A)
### 4.1 구성
```
워크스테이션 (Wi-Fi 같은 망)
  event_sync.py  ── HTTP (LAN) ──>  224 PC2: SonicMotionPlayer + event endpoint (새 폴더)
     (coordinator)                   └ stock(행사) deploy, 음악 재생
                 ── HTTP (LAN) ──>  222 PC2: SonicMotionPlayer + event endpoint (새 설치)
                                     └ 물병 deploy e182107, 음악 없음
```
- 코드 기반: 통합 브랜치 `jihun/feat/g1-aix1223-integration`(#48 세션 소유)을 `jihun/feat/g1-fleet-motion`의 `cbe0805db1`(C1-C5 commit)에서 만든다. 224 공연 기능은 공연 세션의 공유 commit에서 옮긴다(7절). D2-B(워치독, look 120 fleet 설정 등 정식 fleet 기능)는 넣지 않는다.
- PC2 endpoint: `sonic_motion_local_control.serve`와 같은 방식으로 Executor 메서드를 직접 부르는 HTTP 서버. 차이는 LAN 주소에 bind하는 것과 접근 통제(4.8)다. 경로: `GET /clock`, `GET /status`, `POST /prepare`, `/commit`, `/cancel`, `/keepalive`, `/stop_run`. engage/disengage는 넣지 않는다(운영자 전용 유지).
- 워크스테이션 coordinator: `sonic_motion_fleet_core`의 순수 규칙 중 행사에 맞는 것(`valid_status`, `ready`, `left_plan`, `action_for`, `PollHealth`, 시계 추정의 `Probe` 계산)을 그대로 쓰고, 통신만 HTTP로 바꾼다. **`conditions_differ()`는 쓰지 않는다**(R7: 모든 필드를 비교해서, 행사에서 일부러 다른 motion hash와 음악 설정까지 불일치로 본다). 행사 전용 검사 함수를 새 파일에 두고 #48 규칙은 바꾸지 않는다(4.2 단계 4). 10 Hz로 keepalive(= status)를 보내고, 0.8 s 응답이 없으면 그 로봇을 link lost로 본다.

### 4.2 동기 시작 순서
1. 두 PC2 `GET /status`: 둘 다 idle, planner 상태(engaged)인지 확인. 224는 추가로 공연 루프 상태가 `SHOW_WAITING`이어야 한다(4.5b). 하나라도 아니면 시작하지 않는다.
2. 시계 확인 (4.3).
3. `POST /prepare` (run_id, motion, music: 224만 true, start): 각 로봇이 motion과 음악을 private copy로 읽고 재생 조건을 돌려준다.
4. 행사 전용 검사 (R7), 세 종류로 나눈다:
   - 두 로봇 간 동일성: frames, duration, speed, hold, ramp, settle, look, return_s.
   - 승인된 파일: 각 로봇의 motion SHA-256이 승인 조합 표의 자기 값과 같은가.
   - 음악 설정: 224는 음악 재생이고 음악 SHA-256이 표와 같음, 222는 음악 비활성(`music_sha256`이 없음).
   설명: 두 로봇의 motion hash는 서로 비교하지 않는다(222는 222 전용 motion이라 다르다). 대신 **승인된 조합 표**(R1)와 비교한다: 곡마다 (224 motion 이름, 224 SHA-256, 222 motion 이름, 222 SHA-256, 길이). 각 로봇이 prepare에서 돌려준 hash가 표의 자기 값과 다르면 둘 다 cancel. 표는 워크스테이션의 파일(예: `aix-1223/sync-pairs.json`)이고, 사용자가 motion을 확인한 뒤 갱신한다. 음악 hash(224)도 표에 둔다. 하나라도 다르면 둘 다 cancel.
5. `POST /commit` 둘 다 OK → keepalive 시작. 하나라도 실패 → 둘 다 cancel (C3 규칙: commit 뒤 keepalive가 와야 hold를 시작).
6. 재생 중 10 Hz keepalive. 한 로봇이 정지를 시작하면(leaving, link lost, 오류) 다른 로봇에 `stop_run`(run_id). 로봇은 lease(1.0 s) 동안 keepalive가 없으면 스스로 일반 stop.

### 4.3 시계: chrony 있을 때 / 없을 때
- 지금 코드는 PC2 wall clock이 맞다고 가정하고, 로봇 사이 차이가 10 ms를 넘으면 거부한다(`clock_pairs`).
- **chrony 있음:** 그대로. 시작 시각 T(wall)를 두 로봇에 같은 값으로 보낸다.
- **chrony 없음:** coordinator가 각 PC2의 시계 차이를 잰다. `GET /clock` N회(예: 30회), 왕복 시간이 가장 짧은 표본을 쓴다(offset = PC2 wall − 왕복 중간 시각, 불확실성 = 왕복/2). 로봇마다 `start_i = T + offset_i`로 바꿔 보낸다. 두 로봇의 불확실성 합은 **시계 추정 오차의 상한**이다. 실제 시작 오차에는 여기에 scheduling 지연, tick 정렬, controller 처리 지연이 더해진다(R8).
- 판정: 불확실성 합 ≤ 20 ms → 진행; 20-50 ms → 진행하되 "허용 범위" 기록; > 50 ms → 시작 거부(다시 재기). Wi-Fi 왕복 시간은 12/18 리허설에서 잰다.
- **시작 전 추정치와 실제 시작 오차를 구분한다(R2).** 시계 불확실성은 시작 오차의 일부일 뿐이다. 실제 오차에는 각 PC2의 tick 정렬(최대 20 ms 한 tick), Python scheduling 지연, controller 적용 지연이 더해진다. 그래서: (a) 시작 전 "시계 추정 오차"(위 판정), (b) 시작 뒤 "측정 dispatch skew"(4.4)를 따로 기록하고, 20/50 ms 판정은 (b)에 적용한다.
- **표본 검사 (리뷰 R17, R20, R24):** 두 로봇을 번갈아 로봇당 30회 잰다(전체 6 s, 요청당 0.5 s 제한, 정지가 오면 바로 끝). 버리는 표본: 숫자가 아님, 왕복 < 0 또는 > 0.5 s, 요청 안에서 워크스테이션 wall과 monotonic이 5 ms 넘게 어긋남. 로봇당 유효 표본 < 10개이거나 표본이 10 s 넘게 퍼지면 거부한다. 측정 구간 전체도 본다: 워크스테이션 wall − monotonic이 5 ms 넘게 변했거나, 한 로봇의 어떤 표본 offset이 최선 표본과 (두 왕복/2 + 5 ms)보다 크게 다르면 "시계가 측정 중 바뀜, 다시 재기"로 거부한다. 거부되면 운영자가 `p`를 다시 누른다.
- **시작 직후 정지 (R23):** 콘솔은 `p`를 누른 순간 정지 횟수를 읽어 시작 thread에 넘긴다. run이 등록되기 전에 `s`·`q`(또는 다른 운영자 정지)가 오면 setup 첫 검사에서 "Stopped during the setup"으로 끝난다. 등록 뒤의 정지는 run에 바로 닿는다.
- 두 방식 모두 오프라인에서 비교한다(5절). 시계 보정은 대부분 coordinator 쪽 변경이고, Executor는 받은 시각을 그대로 쓴다.

### 4.4 시작 오차 측정
- 각 Executor가 첫 play window를 보낸 시각(자기 monotonic, wall)을 status에 낸다(이미 있는 lag 측정 근처에 추가).
- 보고: dispatch skew = 두 로봇의 첫 play window wall 시각 차이(시계 보정 반영), ± 시계 불확실성. 불확실성 때문에 20/50 ms 판정이 갈리면 "판정 불가".
- 실제 관절 적용 시각은 deploy 피드백(5557)으로 재야 정확하다. 행사 범위에서는 dispatch skew만 판정하고, 적용 skew는 리허설 기록용으로 남긴다.

### 4.5 정지 전파와 Wi-Fi
- 정지 종류: 운영자 key(로컬 endpoint `p`/`i`), coordinator의 Stop All, link lost, lease 만료, 오류. 어느 것이든 다른 로봇에 `stop_run`.
- 정지는 SONIC 종료가 아니다: 일반 stop(level feet → 감속 → 시작 자세 복귀 → planner).
- Wi-Fi 끊김이 1.0 s를 넘으면 그 로봇은 lease로 스스로 멈추고, 다른 로봇도 coordinator가 멈춘다. 리뷰어 결정대로 Wi-Fi라고 1.0 s를 늘리지 않는다. 대신 리허설에서 끊김 빈도를 잰다.
- 음악: 224가 멈추면 음악도 멈춘다(기존 동작). 222만 멈추면 224가 coordinator에 의해 멈추고 음악도 끝난다.

### 4.5-1 출발 허가 (Codex 리뷰, 12/17 구현)
- **문제:** 두 로봇의 hold는 서로 기다리지 않고 시작한다. hold 시작에서 한 대가 빠지면(피드백 끊김, 블렌드 거부) 다른 대는 정지가 닿을 때까지 혼자 춤을 출 수 있었다.
- **로봇:** hold 안에서 허가를 받아야 춤을 시작한다. 자신이 시작 자세를 잡고 pose 모드가 확인된 상태일 때만 허가를 받는다. T - 0.1 s까지 받지 못하면 시작 자세에서 일반 정지로 planner에 돌아간다(`not_released`, 다음 실행은 바로 가능). 허가를 받은 뒤 T 전에 pose 모드가 풀리거나 피드백이 끊기면 바로 빠진다(`pose_mode_lost`). 재생 중과 같이 planner 신호 한두 개는 잡음으로 보고 무시한다.
- **coordinator:** 두 로봇이 모두 `hold_ready`(hold 중이고, 첫 pose 명령 뒤 deploy가 pose 모드를 보고함)일 때부터 keepalive 대신 `POST /release`를 보낸다. 10 Hz로 반복하고 lease도 같이 갱신한다. T - 0.3 s까지 두 대의 허가 확인이 도착하지 않았으면 둘 다 멈춘다. 그때부터 T까지는 매 tick(20 Hz) 두 대의 최근 상태(0.45 s 이내)를 확인하고, 오래됐거나 hold를 벗어났으면 둘 다 멈춘다. T는 두 로봇의 시계 기준으로 더 이른 쪽을 워크스테이션 시계로 바꾼 값이고, 시작 시각을 정한 순간의 기준(wall, monotonic)을 끝까지 쓴다. 시계 측정 중에 워크스테이션 시계가 5 ms 넘게 바뀌면 시작을 거부한다.
- **lease:** 한 번 만료된 lease는 늦게 온 호출로 되살아나지 않는다.
- **버전과 설정:** 허가 규칙을 모르는 예전 player(prepare 답에 `needs_release`가 없음)와 `hold_s` 1.5 s 미만은 확정 전에 거부한다.
- **222 컨트롤러 (sonic-telemetry-20261001, Codex 리뷰 12/18):** 이 컨트롤러는 pose 모드 명령을 받으면 바로 planner 참조를 내려놓는다. 그러면 첫 pose window를 받기 전에도 `planner_reference_active`가 0이 된다. 피드백에는 "pose window를 받았다"는 필드가 없다. 그래서 `hold_ready`는 명령 뒤에 온 0만 확인한다. 명령은 도착하고 pose window만 버려지는 고장이면, 222는 시작 자세를 잡지 못한 채 허가를 받을 수 있다. 그러면 224만 춤을 시작한다. 명령과 pose는 컨트롤러 안에서 서로 다른 구독자로 받으므로(`zmq_manager.hpp`, `zmq_endpoint_interface.hpp`), 프로토콜이 맞아도 pose 구독자 쪽만 고장 날 수 있다. 측정 관절로 확인하면 SONIC의 추종 지연 때문에 정상 실행도 거부할 수 있다. 피드백의 `body_q_target`(컨트롤러가 지금 따라가는 목표 자세, 모든 컨트롤러 버전에 있음)을 쓰면 지연 없이 확인할 수 있다. 다만 시작 자세가 planner 자세와 거의 같으면 구별되지 않는다. **결정 (사용자 12/18): 재생 중 확인.** 재생 중에는 매 tick 컨트롤러의 `body_q_target`이 최근 보낸 pose window 행과 같은지 본다. 비교하는 행은 0.5 s 전부터 0.3 s 앞까지이고, 허용 오차는 0.05 rad다. 0.2 s 동안 계속 다르면 그 로봇은 `reference_not_followed`로 빠지고, coordinator가 다른 로봇도 멈춘다. 그래서 혼자 추는 시간은 대략 0.7 s(멈춘 프레임이 비교 범위에서 빠지는 0.5 s + 0.2 s) 이상이다. 동작이 같은 자세를 빨리 반복하거나 천천히 움직이면 더 길어진다. 시뮬레이션의 `bad_hit`에서는 고장 1.09 s 뒤에 222가 빠졌고, 224는 그 0.10 s 뒤에 멈췄다. 단독 재생에도 같은 확인이 걸린다. 다른 시간은 새 피드백 메시지의 수신 시각으로 센다. 그래서 잘못된 프레임 하나와 짧은 피드백 공백이 겹쳐도 멈추지 않는다. 이번 실행에서 목표 자세를 보낸 컨트롤러가 그 필드를 빼고 보내면 다른 것으로 센다. 이 확인으로 끝난 실행은 고장으로 남는다. 그러면 운영자가 다시 engage하기 전까지 다음 재생을 거부한다. prepare 응답에 `play_check: true`가 없는 player(이 확인이 없는 예전 버전)는 동시 춤 확정 전에 거부한다. `body_q_target`을 보내지 않는 컨트롤러에서는 확인하지 않는다(지금 쓰는 a9d20b2, e182107, 7f14429 계열은 모두 보낸다). 시뮬레이션 case `pose_input_lost_222`가 이 경로를 확인한다. 이 case는 stand-in의 피드백만 고장 낸다.
- **남는 한계:** 두 대가 모두 허가를 받고 T 직전(마지막 0.5 s 안팎)에 한 대가 고장 나면 다른 대는 잠시 혼자 춘다. 정지 전파가 멈추고, 연결까지 끊기면 마지막 keepalive에서 1.0 s 뒤 lease로 멈춘다. 재생 중 고장과 같은 경우다.

### 4.5a 보행과 동기 춤의 상호 배제 (R3)
- 공연 player의 수락 조건을 동기 prepare에도 똑같이 건다: 보행 요청이 살아 있거나 보행 직후 `walk_settle_s`(2 s) 안이면 `sync_prepare`도 거부한다. 수락 검사는 `play`와 `sync_prepare`가 같은 함수(Executor의 `_refusal`)를 거치게 해서 한쪽만 빠지는 일을 막는다.
- 반대로 동기 run이 prepared/committed/play 중이면 walk 스킬은 거부한다(지금 공연 코드의 "motion이 돌면 거부"에 예약 상태를 더함).
- 시험: 보행 직후 1 s에 prepare → 거부; 예약 상태에서 walk → 거부; 보행 정지 2 s 뒤 prepare → 통과.

### 4.5b 공연 루프 상태와 경쟁 (R5, R6)
`w`를 누른 순간과 실제 대기 완료는 다르다(지금 `sonic_show.hold()`는 누르는 즉시 WAITING을 출력한다). 멘트 재생 중에는 player가 idle이어도 공연은 진행 중이다. 그래서 공연 루프가 자기 상태를 내고, coordinator는 그것으로만 시작을 허용한다.

| 공연 상태 | 의미 | 동기 시작 |
|---|---|---|
| `SHOW_RUNNING` | 멘트 또는 춤 진행 중 | 거부 |
| `SHOW_WAIT_REQUESTED` | `w` 또는 공연 시간 종료, 지금 순서(멘트+춤)가 끝나기를 기다림 | 거부 |
| `SHOW_WAITING` | 지금 순서가 끝났고(춤이면 planner 복귀 확인), 다음 순서를 시작하지 않음 | 허용 |
| (player 쪽) 동기 예약 | prepared/committed | 중복 요청 거부 (기존 busy) |
| (player 쪽) 동기 재생 | hold/play/return | 거부 (기존 busy) |

- 전달 방법: 공연 루프(sonic_show)가 PC2의 상태 파일(원자적 쓰기: state, 시각, pid)에 쓴다. 행사 endpoint의 `GET /status`가 이 파일을 읽어 `show` 필드로 낸다. 파일이 없거나, pid가 살아 있지 않거나, 시각이 오래됐으면(예: 2 s) `SHOW_UNKNOWN`으로 내고 동기 시작을 거부한다. 222는 공연 루프가 없으므로 coordinator 설정에서 224만 공연 상태를 요구한다.
- 동기 춤이 끝나도 공연 루프는 `SHOW_WAITING`에 머문다. 자동 재개하지 않고 운영자의 `s`를 기다린다.
- 경쟁 처리 (시험 대상):
  | 상황 | 기대 동작 |
  |---|---|
  | 동기 prepare 직후 운영자 `s` | 공연 루프의 play_motion이 player의 busy로 거부됨. 루프는 재시도하지 않고 `SHOW_WAITING`으로 돌아가 이유를 출력 |
  | 멘트 재생 중 동기 시작 요청 | 공연 상태가 `SHOW_RUNNING` 또는 `SHOW_WAIT_REQUESTED`라 거부 |
  | 보행 직후 재시도 루프 중 `w` | 재시도를 멈추고 `SHOW_WAITING` (춤을 시작하지 않았으므로) |
  | 두 운영자가 단독 춤과 동기 춤을 동시에 요청 | player의 `_lifecycle` lock이 하나만 받음. 동기 쪽이 지면 coordinator가 둘 다 cancel |
  | 동기 춤 중 공연 시간 종료 | 공연 루프는 이미 대기 중이라 아무것도 하지 않음 |
  | 동기 예약·재생 중 walk 또는 greeter 요청 | player busy로 거부 |

### 4.6 두 controller의 차이 (리뷰어 요청)
| 항목 | 222 물병 deploy (e182107) | 224 행사 deploy (a9d20b2 + 로컬 패치; 아래는 a9d20b2 소스 기준) | #48 검증 controller (c28d31c7d2, guard off = C3) |
|---|---|---|---|
| 춤 v1 pose window | 받음 (stand-in 확인) | 받음 (12/14 하드웨어 6회) | 받음 (guard off) |
| pose 모드 전환 뒤 5 s 데이터 없음 | **deploy 종료 (damping)** (`zmq_manager.hpp:433`) | 이 규칙 없음 (로컬 패치는 미확인) | 이 규칙 없음 (planner 초기화 5 s만 확인) |
| 입력 끊김 (첫 데이터 뒤) | 마지막 프레임 유지 | 확인 필요 | 마지막 프레임 유지 (D2-A, 46 frame 여유) |
| `--harness-planner-hold` | 켬 (planner 메시지 1 s 끊겨도 팔·손 목표 유지) | 없음 | 없음 |
| 춤 → 물병 v4 전환 | planner 거치면 됨 (오프라인) | 해당 없음 | 해당 없음 |
| planner 메시지 1 s 없음 | IDLE로 (harness hold면 팔·손 목표 유지) | IDLE로 (`PLANNER_TIMEOUT`) | IDLE로 |
| W-b 워치독 결과 적용 | **적용 안 됨** (행사에 워치독 없음) | 적용 안 됨 | 이 controller 기준 결과 |
- 결론: #48의 W-b와 물리 검증 결과는 행사 deploy에 그대로 쓰지 않는다.

### 4.6a 워치독 없는 행사 구성의 장애 대응 범위 (R9)
| 장애 | 이 설계가 하는 일 | 보장하지 않는 것 | 시험 |
|---|---|---|---|
| coordinator 종료 | 두 로봇 모두 lease(1.0 s) 만료로 일반 stop | - | 오프라인 |
| Wi-Fi 단절 (한쪽) | 끊긴 로봇은 lease로 stop, 다른 로봇은 coordinator가 link lost(0.8 s) 뒤 stop_run | 끊긴 쪽의 종료 결과는 다시 연결될 때까지 알 수 없음 → "확인 불가"로 표시 | 오프라인 (netem) |
| 한쪽 Executor 종료 | 다른 로봇은 coordinator가 stop. 종료된 쪽 로봇은 **deploy가 마지막 프레임을 유지**(입력 끊김, W-b 없음) | 종료된 쪽의 안전한 복귀. 종료된 쪽은 "확인 불가" | 오프라인 (stand-in) |
| controller 피드백 유실 | Executor가 planner 복귀를 확인 못 하면 결과를 `confirmed`로 쓰지 않음(기존 규칙). coordinator는 그 로봇을 "확인 불가"로 표시 | - | 오프라인 |
| controller(deploy) 종료 | Executor가 피드백 끊김으로 실패 처리. coordinator는 운영자 경보, **다음 동기 시작과 공연 재개를 막음**(그 로봇이 다시 engaged 상태를 보고할 때까지) | 로봇 자세 (deploy 종료 = damping) | 오프라인 (stand-in 종료) |
- 규칙: 확인되지 않은 종료를 성공으로 표시하지 않는다. coordinator 화면에는 로봇별로 `confirmed` / `failed` / `unknown`을 따로 낸다.
- **남는 위험 (하드웨어 승인 단계에서 판단):** 재생 중 Executor나 Host 프로세스가 죽으면 그 로봇은 마지막 프레임을 유지한 채 서 있고, 자동으로 시작 자세로 돌아가지 않는다(행사 구성에 W-b 없음). 운영자가 그 로봇의 deploy를 보고 판단한다(SONIC 종료는 'O'로만).

### 4.8 행사 endpoint 접근 통제 (R4, 사용자 답 12/16 반영)
- 전제 (사용자): 행사 Wi-Fi는 **전용 라우터**이고, 지정된 워크스테이션, 맥북, PC2 두 대만 연결한다. 접근 통제는 진행 인원이 한다. coordinator는 **워크스테이션에서만** 실행한다(맥북은 워크스테이션에 접속해서 조작할 뿐 endpoint를 부르지 않는다).
- bind: 그 PC2의 행사 Wi-Fi 주소 하나(모든 인터페이스 아님). 포트 7793.
- 허용 주소: 설정된 워크스테이션 IP 하나(현장 망 192.168.0.x에서 워크스테이션은 192.168.0.62, 물병 세션 전달 12/16). 다르면 403, 상태 변화 없음. 목적은 실수로 다른 기기가 부르는 것을 막는 것이다.
- token: **쓰지 않는다.** 닫힌 망과 사람의 출입 관리가 그 역할을 한다. 파일 배포와 관리만 늘어난다.
- 요청 검사(버그 방어): JSON 크기 상한 4096 바이트, 필드 이름과 타입(run_id 32자리 hex, motion 이름 `[A-Za-z0-9_]{1,64}`, 시각은 유한한 수, music은 bool). 틀리면 400, 상태 변화 없음.
- 노출 범위: 4.1의 7개 경로만. engage/disengage, 단독 play, walk, SONIC 종료는 없다.
- 전제가 바뀌면(예: 행사장 공용 Wi-Fi 사용) 이 절을 다시 검토한다(token 추가 등).

### 4.7 PC2 설치
- 224: 새 폴더(예: `~/jihun/dimos-aix1223`)에 통합 브랜치를 `pc2-dance.sh deploy`와 같은 방식으로 복사·설치한다. 기존 `~/jihun/dimos-dance`, `~/jihun/dance-kit`, `~/dance/kit`과 공연 세션의 `~/jihun/dimos-show`(224 단독 공연 fallback)는 그대로 둔다. 같은 시각에는 한 player만 5556을 쓴다.
- 222: 춤 player 환경이 없으므로 새 폴더(예: `~/jihun/dimos-aix1223`)에 설치하고, 222 전용 춤 kit(222 춤 세션 산출물)을 둔다. 물병 deploy와 harness 폴더는 건드리지 않는다.
- endpoint 포트는 7793(4.8). 허용 IP는 워크스테이션의 행사 Wi-Fi 주소.

## 4.9 통합 범위 (리뷰어 요청 1, 6)
공연 세션 diff(읽기만 함, 12/16 기준 player +219/−5줄)를 #48 구조에 옮길 곳:
| 공연 변경 | e2880e23de 위치 | 통합 브랜치 위치 | 예상 충돌 |
|---|---|---|---|
| walk 설정 5개 | `SonicMotionPlayerConfig` | `SonicMotionExecutorConfig` (transmit 경로가 Executor에 있음) | 낮음 |
| `walk` 스킬 | `SonicMotionPlayer` | `SonicMotionPlayer` (스킬은 여기) | 낮음 |
| `_walk_wait` 수락 조건 | play_motion, engage/disengage | Executor `_refusal` (play와 sync_prepare 공통), `_engage`/`_disengage` | 중간: `_refusal`, `_engage`는 C2/C3에서 바뀜 |
| `_standing`, `_planner_message` (idle 대신) | `_send_tick` | Executor transmit tick (C3에서 sync hold/align 로직이 들어간 곳) | **높음**: 같은 tick 함수를 양쪽이 고침 |
| `_heading_feedback`, heading 저장 | `_receive` | Executor `_receive` (C2/C3에서 lease, freshness 추가) | 중간 |
| `encode_planner_motion` | sonic_reference.py | 같음 | 낮음 |
| greeter.py, sonic_show.py, tool_make_greeter_motions.py | 새 파일 / 작은 변경 | 그대로 가져옴. sonic_show 루프에 동기 춤 단계를 추가 | 낮음 |
| pc2-dance.sh `show`, RUNBOOK 9절 | | 가져와서 10절(fleet)과 겹치는 곳 정리 | 중간 (문서) |
- 넣지 않는 것: D2-B의 watchdog, takeover snapshot, `reference_bind` 변경, fleet look 120, root heartbeat 요구, Host 관련 설정. 통합 브랜치의 fleet 관련 코드는 C1-C5 그대로 두고 행사에서는 쓰지 않는다(행사 blueprint에 넣지 않음).
- 순서: 공연 세션의 공유 commit을 받은 뒤 옮긴다. 그 전에는 동기 endpoint와 coordinator만 통합 브랜치에서 만든다(공연 코드와 안 겹침).
- 기준선 시험: 공연 세션의 새 시험(test_sonic_motion_player.py의 walk 시험, test_sonic_show.py)을 통합 브랜치에서도 통과시킨다. 보호 대상 시험 4개는 공연 세션이 바꾼 내용을 따른다(그쪽 변경이 기준).

## 5. 오프라인 검증 계획 (워크스테이션, lo만 있는 netns)
- 구성: stand-in 2개(222용 e182107 빌드, 224용은 확인된 빌드 또는 release 빌드), 두 Executor + endpoint, coordinator. Wi-Fi 흉내는 `tc netem` 지연·jitter·손실.
| 시험 | 통과 기준 |
|---|---|
| 동기 시작 10회 (chrony 가정, 시계 차이 0) | dispatch skew ≤ 20 ms |
| 시계 차이 주입 ±200 ms, 보정 없음 | 시작 거부 (clock check) |
| 시계 차이 주입 ±200 ms, 보정 있음, netem 지연 20±10 ms | 불확실성 합 기록, dispatch skew ≤ 50 ms 또는 판정 불가로 정확히 분류 |
| 한 로봇 운영자 stop (play 중) | 다른 로봇 정지 시작, 전파 지연 기록 |
| prepare 실패 / 조건 불일치 / commit 실패 | 둘 다 cancel, 아무도 움직이지 않음 |
| coordinator 강제 종료 | 두 로봇 모두 lease로 일반 stop |
| 한 로봇 Wi-Fi 1.5 s 끊김 (netem 100 % 손실) | 그 로봇 lease 정지, 다른 로봇 coordinator 정지 |
| 222 춤 끝 → 물병 harness | 기존 aix1223 시험 통과 유지 |
| 기존 단일 로봇 회귀 | 공연 세션의 시험과 #48 시험이 통합 브랜치에서 통과 |
| 보행 ↔ 동기 상호 배제 (4.5a) | 세 경우 모두 기대대로 |
| endpoint 접근 통제 (4.8) | 다른 주소 403, 잘못된 JSON·필드 400, 상태 변화 없음 |
| 승인 조합 표와 다른 motion | 둘 다 cancel |
| 공연 루프 → 동기 춤 → greeter (player 교체 없음) | 한 player로 끝까지 |
| 공연 상태 `SHOW_RUNNING` / `WAIT_REQUESTED` / `UNKNOWN`(파일 없음, pid 없음, 오래됨)에서 동기 시작 | 거부 |
| 4.5b 경쟁 6가지 | 표의 기대 동작 |
| Executor 종료 (한쪽), deploy 종료 (한쪽), 피드백 유실 (4.6a) | 다른 로봇 stop, 종료된 쪽 `unknown`/`failed`, 다음 동기 시작 차단, 성공으로 표시 안 함 |
| 동기 춤 끝 | 공연 루프 `SHOW_WAITING` 유지, 자동 재개 없음 |

## 6. 하드웨어 단계 (별도 승인 필요)
1. 224 행사 deploy 빌드 확인 (읽기만 하는 SSH).
2. 222 PC2 춤 player 설치 (새 폴더).
3. 12/18 리허설(현장, 기능별 개별 실행)에서 잴 것: 두 PC2의 Wi-Fi 왕복 시간 분포, 시계 차이와 chrony 가능 여부, keepalive 끊김 빈도. 행사 동기 춤 자체는 리허설 범위가 아니다(사용자 계획).
4. 12/22 전: 2대 동기 시작 하드웨어 시험 (사용자가 SONIC 시작, gantry 또는 줄로 받친 상태).

## 7. 통합 일정 (공연 세션 답 반영, 12/16)
공연 세션 상태: 공유 commit 없음(사용자 승인 대기). 순서 = 안전 리뷰와 수정 → 전체 시험 → 사용자에게 로컬 commit 승인 요청 → SHA 전달. 보행 코드는 안전 리뷰 결과로 한 번 더 바뀔 수 있다. 하드웨어에서 바뀔 수 있는 값: `walk_heading_tol`, `walk_burst_s`, `--line-delay-s`, greeter 모션 npz.
| 시점 | 할 일 |
|---|---|
| 지금 ~ 1차 통합 전 | 통합 브랜치에서 동기 endpoint, coordinator, 시계 보정, 접근 통제 (공연 코드와 안 겹치는 파일) |
| 1차 통합: 공연 세션 안전 리뷰 수정 commit (12/17 예상) | 공연 기능 옮기기 (4.9), 상호 배제, 통합 시험 |
| 12/18 리허설 | 새 개발 없음. 224는 공연 세션의 단독 공연(fallback)으로 바닥 확인 |
| 최종 통합: 224 하드웨어에서 보행(공연 설계 7b)과 greeter 모션(6c) 통과 뒤 (12/19-12/21) | 바뀐 값 반영, 통합 버전 하드웨어 시험 |
| 12/22 | 통합 버전이 검증 안 되면 224 단독 공연으로 진행 |

**공연 루프와 동기 춤의 연결 (확정, 12/16 리뷰어 승인):** 224 단독 공연 → 운영자 `w` 또는 공연 시간 종료 → 지금 순서 정상 종료와 `SHOW_WAITING` 확인 → 워크스테이션 coordinator가 2대 동기 춤 시작 → 두 로봇 종료 확인 → 224 greeter / 222 물병 전달(운영자의 명시적 조작). 공연 루프는 coordinator를 부르지 않고, 동기 춤 뒤 자동 재개하지 않는다.

| 조작 | 담당 |
|---|---|
| 224 단독 공연 시작·재개 | 224 공연 콘솔 `s` |
| 224 공연 대기 요청 | 224 공연 콘솔 `w` |
| 2대 동기 춤 시작 | 워크스테이션 coordinator |
| 2대 동기 춤 정지 | 워크스테이션 coordinator 또는 각 PC2 로컬 key |
| 동기 춤 이후 다음 순서 | 운영자 명시적 조작 |

**heading 필드 (보행용, 소스 확인):** e182107(222)은 `base_quat_measured`, `reference_heading_quat`, `planner_reference_active`가 모두 있다. a9d20b2(224 기준 commit)에는 `base_quat_measured`만 있다. 224 로컬 패치가 나머지를 더한 것으로 보이며, live 메시지로 확인해야 한다. 없으면 walk는 "no usable heading"으로 거부된다(안전한 쪽).
- 예비안(①): 동기 춤을 독립 시연으로 따로 할 때만, 통합 player와 dimos-show를 바꿔 띄운다.

## 8. 확정된 사항과 열린 질문
확정 (12/16): 224 player 하나(③, 통합 브랜치), 동기 시작은 `w` 대기 뒤 워크스테이션 coordinator, 동기 춤 뒤 자동 재개 없음, dimos-show는 224 단독 공연 fallback, D2-B 제외, 기준 `cbe0805db1`.

열린 질문:
1. 224 행사 deploy의 로컬 패치 내용 (a9d20b2 소스에는 5 s 규칙, harness hold, `reference_heading_quat`, `planner_reference_active`가 없다). 하드웨어 단계에서 확인.
2. 222 전용 춤 motion의 길이와 frames (222 춤 세션). 승인 조합 표의 값.
3. 공연 상태 파일의 위치와 freshness 시간 (구현 계획에서 정함).
