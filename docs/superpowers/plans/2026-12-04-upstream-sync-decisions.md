# upstream 동기화: 결정이 필요한 항목

- 작성: 2026-12-04
- 대상: fork main `53f9d6d53e`(PR #36 병합 직후)에 upstream(dimensionalOS/dimos) main을 병합
- 작업 브랜치: `jihun/chore/merge-upstream-20261204` (worktree `/home/jihun/work/dimos-upstream-sync`, 아직 커밋 없음)
- 목적: 이 동기화를 별도 PR로 먼저 끝낸다. 그 위에 G1 frontier 작업(PR #37의 Step 1–3)을 다시 올린다.

## 0. 결정 결과 (2026-12-08)

| # | 결정 | 적용한 내용 |
|---|---|---|
| D1 | (a) | `c1ff37f820`까지 병합 |
| D2 | (a) | `Dockerfile.base`를 CycloneDDS 11.1.0(sha256 `ac1a07cf…`)으로 바꿈. `ENABLE_SSL`, `ENABLE_SECURITY`는 upstream 문서처럼 끔. 기반 이미지 tag를 `dimos-g1-sonic-navigation-base:20261208-cdds11`로 바꿔 예전 이미지를 되돌림용으로 남김. 11.1은 타입 정보를 제공하므로 sensor module의 동적 IDL 타입 두 곳에 `cast` 추가 |
| D3 | (c) | pc2 그래프 설정 2개와 peer host에 `zenoh_shm: false`. `run_two_host.sh`의 `ulimit -l`을 1 GiB로 올림. **후속**: SHM overhead(locked memory 사용량)를 측정하고 상한을 정한다 |
| D4 | upstream | `Cargo.toml` 블록 삭제 |
| D5 | (a) | fork blueprint 위치 유지 |
| D6 | (b) | 팔 prompt를 fork 전용 파일 `g1/sonic_arm_prompts.py`로 옮기고 `system_prompt.py`는 삭제 |
| D7 | (b), upstream 방식 | `g1/sonic_navigation_mount.py`가 `g1.urdf`의 `mid360_joint`, `waist_roll_joint` 원점을 읽고 MID-360의 뒤집힌 장착(180° roll)을 더함. upstream `groot_wbc`와 같은 방식이다. yourdfpy는 aarch64용이 없어 표준 라이브러리 XML 파서를 씀. 하드웨어 승인 값과 같은지 시험(`test_sonic_navigation_mount.py`). 승인 파일 2개와 harness의 `mount` 문자열을 `sonic_navigation_mount.torso_to_mid360`으로 바꿈. 지난 세션 기록은 그대로 둠 |
| D8 | (b) | upstream `global_planner.py`에서 다시 옮김. 결과는 PR #37 해결본과 같은 논리다(중간 info 로그 1줄만 뺌). `test_controllers.py`는 fork main 버전을 그대로 씀(PR #37 버전에서 빠졌던 `test_sonic_follower_envelope` 포함) |
| D9 | (b) | upstream `ci.yml` + fork 정책: `changes` 경로 필터, 부분 실행, apt 캐시, ARM/macOS 게이트. upstream의 `pr-description` job, rust 20분, tests 45분을 받아들임. upstream의 rust job이 fmt만 남아서 apt 캐시 anchor를 `pyo3` job으로 옮김 |
| D10 | 확인 | README의 viewer 절에 `visualization` extra 안내 추가. 부록 B의 카메라 시험은 지워진 blueprint 대신 두 모듈로 직접 구성 |
| 추가 발견 | 수정 | upstream의 `tests` 의존성 그룹이 x86에서 진짜 cyclonedds 11.1을 설치한다. 두-호스트 DDS shim 시험 2개가 "cyclonedds가 없다"고 가정하고 있었다. 다른 시험이 먼저 가져온 진짜 모듈을 지우도록 고침. 시뮬레이션 프로세스 안에서 sender보다 먼저 cyclonedds를 가져오는 코드가 있으면 shim을 우회하므로, 101개 시험에서 확인한다 |

**시험 (2026-12-08, 해결 후)**: `pytest dimos/robot/unitree/g1 dimos/navigation dimos/mapping dimos/core dimos/hardware/sensors/camera dimos/protocol/service docs/artifacts/g1_navigation_sonic_20261013`. 2503 통과, 22 실패. 18개는 부록 C와 같다(병합 탓 아님). 4개는 위 "추가 발견"(2개)과 LFS 파일을 꺼내지 않은 환경(2개)이었고, 고친 뒤 G1·camera·artifact 시험 1324개가 모두 통과했다. mypy(G1, planner, camera 110 파일) 통과.

**두-호스트 시뮬레이션 (2026-12-08, h100)**: `sync-c1ff-04`, 101개 모두 통과. 처음 돌렸을 때 upstream `autoconnect()`가 `MetaBlueprint`를 돌려주어 harness가 첫 케이스에서 멈췄다(`6a727c7df3`에서 고침). sensor sender는 진짜 cyclonedds가 아니라 shim을 받았다(lidar/IMU freeze 케이스 통과). h100 사본에는 PR #37의 harness 커밋 `38d7a9ab34`, `bf28b5f327`(공유 서버 실행, h100 engine profile)을 이 브랜치 밖에서 적용했다.

**실기체 pc2_222 (2026-12-09)**: CycloneDDS 11.1.0 base 이미지로 다시 설치.
- 설치 기록: 12-03 환경 fingerprint가 다른 프로젝트(`physical_ai_agent`, 12-07 갱신) 때문에 맞지 않아 기준을 새로 잡았다(이전 기준은 `environment-before.sha256.20261203`). 첫 이미지 빌드는 DNS 실패로 멈춰 `attempt8-dns-fail`로 보관.
- `--check-only` 준비 완료. DDS 11 reader가 robot의 0.10.x writer에서 lidar 10 Hz, IMU 201 Hz, lowstate 1039 Hz를 받았다. 이전 이미지와 같은 값.
- `session-20261209-1`: `idle`, `operator_stop` 통과. `session-20261209-2`: `forward_020`, `curve_left_020`, `curve_right_020`, `turn_left_020` ×3 통과, 보행 값은 12-04와 같은 범위.
- `goal_1m` 4회는 출발 전에 거부됐다(0.5 m 안 점유 셀 3개: 뒤 2개는 지지 크레인, 왼쪽 0.35 m에 1개). 같은 거부가 이전 이미지(12-03, 12-04)에서도 있었으므로 이 병합 탓이 아니다.

## 1. 요약

- fork와 upstream의 공통 조상은 `788a5c5316`이다. 그 뒤 upstream 커밋은 91개다.
- PR #37이 쓴 upstream 기준점 `ff477b5da5` 뒤로도 upstream 커밋이 32개 더 있다.
- 최신 upstream(`c1ff37f820`)을 시험 병합하면 텍스트 충돌이 9곳 생긴다.
- 텍스트 충돌은 없지만 깨지는 곳이 4곳 더 있다. upstream이 지운 모듈을 fork 코드가 아직 쓰기 때문이다.
- 결정이 필요한 항목은 아래 D1–D3, D5–D9 여덟 개다. D4와 D10은 확인만 하면 된다. 항목마다 추천안을 적었다.
- **시험 병합 후 테스트**(2026-12-04): 임시 해결본으로 `pytest dimos/robot/unitree/g1 dimos/navigation dimos/mapping dimos/core`를 돌렸다. 결과는 **2216 통과, 18 실패, 12 건너뜀**이다. 실패 18개 중 병합 자체 때문에 생긴 것은 없다(부록 C).
  - 임시 해결본은 다음과 같다: D5 (a), D6 파일 유지, D7 파일 되살림, D8 (a), D9 (a), `test_sonic_navigation_graph.py`의 import 경로 수정, `uv lock`, `all_blueprints.py` 재생성.
  - D6과 D7에서 추천안을 고르면 작은 수정이 더 필요하다. 그 뒤에 다시 시험한다.
- **아직 하지 않은 것**:
  - 두-호스트 시뮬레이션 101개
  - pc2 이미지 재빌드(D2)
  - 하드웨어 확인

## 2. 결정 항목

각 항목은 "무엇이 바뀌었나 → 선택지 → 추천"의 순서로 적었다.

### D1. 어느 upstream 커밋까지 맞출까

- **현황**: PR #37은 `ff477b5da5`(12-01)를 기준으로 만들고 시험했다. 지금 upstream main은 그보다 32커밋 뒤인 `c1ff37f820`이다.
- **그 32커밋에 들어 있는 큰 변경**:
  - cyclonedds 11.1 (#5330)
  - dimos bake 제거 (#5652)
  - G1 recording 모듈 제거 (#5631)
  - zenoh SHM 끄기 스위치 (#5642)
  - Rust SHM 풀 확대 (#5620)
  - rerun을 선택 의존성으로 변경 (#5613)
- **선택지**:
  - (a) 최신 `c1ff37f820`
  - (b) `ff477b5da5`
- **추천: (a)**. (b)로 맞추면 위의 큰 변경을 곧 다시 동기화해야 한다. 충돌 수도 (a) 9곳, (b) 7곳으로 비슷하다.

### D2. CycloneDDS 0.10.5 → 11.1 (#5330)

- **현황**:
  - upstream은 `cyclonedds>=11.1.0`과 `unitree-sdk2py-dimos>=1.0.4`를 요구한다.
  - fork의 pc2 이미지(`Dockerfile.base`)는 CycloneDDS **0.10.5** C 라이브러리를 직접 빌드한다.
  - pc2에서 DDS를 읽는 코드는 sensor sender, readiness probe, extrinsic check다.
  - 로봇 본체와 SONIC native controller(`g1_deploy_onnx_ref`)는 unitree_sdk2 안의 0.10.x를 쓴다. native는 별도 프로세스이므로 직접 영향은 없다.
- **조사 결과**:
  - cyclonedds 11.1에는 Linux arm64 wheel이 없다. 그래서 pc2(Jetson, arm64)에서는 Python 패키지를 `CYCLONEDDS_HOME`의 C 라이브러리로 빌드한다. 이때 C 라이브러리도 **같은 11.1.0**이어야 한다(upstream `docs/usage/transports/dds.md`).
  - 따라서 pc2 `Dockerfile.base`의 0.10.5 빌드를 11.1.0으로 바꿔야 한다. 그러면 pc2 이미지를 다시 빌드하고 다시 설치해야 한다.
  - 워크스테이션(x86_64)은 wheel에 C 라이브러리가 들어 있어 따로 할 일이 없다.
  - DDS를 직접 쓰는 fork 코드는 다음과 같다: sensor module, readiness probe, extrinsic check, smoke, `g1_tf_publisher`, `dds_sdk`, `wholebody_connection`.
- **확인해야 할 것**: DDS 11 reader가 로봇 본체의 0.10.x writer와 실제로 통신되는지. upstream은 sdk 1.0.4에서 "로봇 메시지와 맞는다"고 적었지만, 우리 로봇(222)에서는 아직 확인하지 않았다.
- **선택지**:
  - (a) upstream을 따른다. pc2 `Dockerfile.base`의 CycloneDDS를 11.1로 올리고, pc2_222에서 `--check-only`와 짧은 세션으로 확인한다.
  - (b) fork에서 0.10.5로 고정한다. uv override를 쓰며, upstream과 계속 어긋난다.
- **추천: (a)**. 단, 동기화 PR은 pc2 하드웨어 확인(`--check-only`, `idle`, `forward_020`)을 통과한 뒤에 병합한다.

### D3. zenoh 공유 메모리(SHM)와 locked memory 한도 (#5387, #5620, #5642)

- **현황**:
  - upstream은 Python에서 zenoh SHM을 켰다. 세션마다 메모리 풀을 고정(lock)하고, 필요한 한도를 64 MiB로 본다(`REQUIRED_MEMLOCK_BYTES`).
  - 한도가 모자라면 큰 메시지가 **조용히 사라진다**. 우리는 이미 two-host 시뮬레이션에서 `global_map`이 사라지는 것을 겪었다. PR #37은 `ulimit -l 1048576`으로 해결했다.
  - fork main의 `run_two_host.sh`는 아직 `ulimit -l 65536`(64 MiB)이다.
  - pc2 그래프 컨테이너는 `--ulimit memlock=67108864`(64 MiB)이다. 그래프에는 worker가 여러 개 있다.
  - upstream은 `GlobalConfig.zenoh_shm`(기본 True)이라는 끄기 스위치를 추가했다.
- **선택지**:
  - (a) SONIC 설정에서 `zenoh_shm: false`로 둔다. 대상은 pc2 그래프 설정 JSON과 peer host다. 메시지 크기가 작아 SHM의 이득도 작다.
  - (b) 한도를 넉넉히 올린다. 시뮬레이션 harness는 1 GiB, pc2 컨테이너도 크게 올린다.
  - (c) 둘 다 한다.
- **추천: (c)**. 실제 로봇 경로(pc2, peer)는 (a)로 조용한 손실 가능성을 없앤다. harness는 PR #37의 1 GiB를 가져온다. -&gt; 이후 overhead 측정하여 상한선은 두어야 함
- **후속 측정 (2026-12-10, h100, #37 재구성 브랜치)**: 컨테이너의 모든 프로세스의 `VmLck`를 1초마다 읽었다. 요약은 `two-host-sim/<run>/locked-memory.json`에 있다.
  - `frontier-v2-01` (D3 그대로, pc2 그래프와 peer host는 SHM off): 프로세스당 최대 50.6 MiB(시뮬레이션 프로세스), 합계 최대 67.9 MiB. 101/101 통과.
  - `frontier-v2-shm` (측정 전용, h100 사본에서만 peer host SHM on): 프로세스당 최대 215.6 MiB(peer host), 합계 최대 830 MiB(12개 프로세스). Rust `voxel_ray_tracing`도 147.8 MiB를 고정했다. 101/101 통과.
  - 풀은 세션마다 약 16 MiB씩 늘어난다. SHM이 켜진 peer host의 측정값(216 MiB)은 upstream의 64 MiB(`REQUIRED_MEMLOCK_BYTES`)보다 크다. 이전에 64 MiB에서 `global_map`이 사라진 일과 맞는 설명이다. 다만 이번 세 실행에는 64 MiB에서 손실을 재현한 대조 실행이 없다.
  - 측정은 1초 간격이라 1초보다 짧은 최대값은 놓칠 수 있다.
  - **상한**: harness의 `ulimit -l`을 1 GiB에서 512 MiB로 내린다. peer host SHM on 측정 최대값(216 MiB)의 2.4배이고, D3 설정 값(51 MiB)의 10배다. 512 MiB 자체는 D3 설정(`frontier-v2-cap`)에서만 검증했다. SHM on에서의 여유는 측정값으로 계산한 추정이다. 실기체 경로(pc2, peer)는 SHM off를 유지한다.

### D4. dimos bake 제거 (#5652)와 fork의 ray-map 설정: 결정 불필요, upstream을 따른다

- **현황**: upstream은 Rust native module의 "bake" 방식을 없앴고, `Cargo.toml`의 `[package.metadata.dimos.module…]` 블록도 지웠다. fork main이 이 블록에 ray-map 설정(`threads = 2`, `clear_region` 입력 등)을 넣어 두어서 충돌했다.
- **조사 결과**:
  - 이 블록은 bake의 코드 생성에서만 읽혔다.
  - ray-map의 입출력 stream과 `worker_threads`는 Python module config(`dimos/mapping/ray_tracing/module.py`)에 있다.
  - fork의 `clear_region` 입력은 병합 결과에 그대로 남는다.
- **처리**: 블록을 지우고 upstream의 `dimos-module` rev를 따른다. 시뮬레이션 101개 시험에 `refresh_map`과 `clear_region` 동작이 들어 있으므로 그 시험으로 확인한다.

### D5. G1 blueprint 구조 개편과 fork 전용 blueprint의 위치

- **현황**: upstream은 G1 blueprint를 크게 정리했다.
  - 지운 것: `agentic/`, `perceptive/`, `basic/`의 여러 파일, `primitive/unitree_g1_primitive_no_nav.py`
  - 옮긴 것: `groot_wbc`를 `primitive/`로 옮겼다.
  - 추가한 것: `blueprints/unitree_g1.py`
- **fork 전용 blueprint와 지금 위치**:
  - `agentic/unitree_g1_sonic_arm_agentic.py`
  - `agentic/unitree_g1_sonic_arm_dual_agentic.py`
  - `agentic/unitree_g1_sonic_navigation_agent.py`
  - `basic/unitree_g1_sonic_arm*.py`
  - `navigation/unitree_g1_sonic_navigation_{pc2,pc2_agentic,peer}.py`
- git은 SONIC navigation blueprint 3개를 `primitive/`로 옮기라고 제안했다(디렉터리 이름 변경 충돌).
- **선택지**:
  - (a) fork 파일은 지금 위치에 둔다. 폴더가 upstream에서 사라져도 fork 파일만 남는다. 이름(`unitree-g1-sonic-…`)과 import 경로가 그대로이므로 배포 스크립트, 문서, 시험이 바뀌지 않는다.
  - (b) upstream의 새 구조에 맞춰 옮긴다. 예: `primitive/`. 배포 스크립트, 문서, 테스트 경로를 함께 고쳐야 한다.
- **추천: (a)**. 구조 정리는 필요할 때 별도 PR로 한다.

### D6. G1 system prompt 삭제와 fork의 팔(arm) prompt

- **현황**:
  - upstream은 `dimos/robot/unitree/g1/system_prompt.py`를 지웠다(modify/delete 충돌).
  - fork는 이 파일에 팔 prompt 두 개(`G1_SONIC_ARM_SYSTEM_PROMPT`, `G1_SONIC_DUAL_ARM_SYSTEM_PROMPT`)를 추가했다.
  - 이 prompt를 팔 agentic blueprint 2개와 팔 skill 테스트 2개가 쓴다.
- **선택지**:
  - (a) 파일을 fork 소유로 남긴다. upstream 쪽 G1 일반 prompt는 지운다.
  - (b) 팔 prompt를 쓰는 곳(예: `sonic_arm_skill.py`)으로 옮기고 파일을 지운다.
- **추천: (b)**. upstream이 지운 파일을 되살리지 않아야 다음 동기화 때 같은 충돌이 다시 나지 않는다.

### D7. `g1_tf_publisher.py` 삭제(#5631)와 SONIC의 MID-360 마운트

- **현황**:
  - upstream은 G1 recording 모듈을 지우면서 `g1_tf_publisher.py`도 지웠다.
  - 이 파일의 `torso_to_mid360()`은 SONIC 내비게이션의 핵심 값이다. 몸통에서 MID-360 라이다까지의 마운트 변환이다.
  - fork에서 10곳이 이 함수를 쓴다: sensor module, peer host, assemble, extrinsic check, walk harness, 시험들.
  - 텍스트 충돌이 없어서, 그대로 병합하면 import가 깨진다.
  - 마운트 승인 파일(`extrinsic-acceptance-*.json`)에는 `"mount": "g1_tf_publisher.torso_to_mid360"`이라는 문자열이 들어 있고, harness가 이 문자열을 확인한다.
- **선택지**:
  - (a) `g1_tf_publisher.py`를 fork 소유로 되살린다. `G1TfPublisher` 모듈과 함께 되살리며, 변경이 가장 적다.
  - (b) `torso_to_mid360()`만 SONIC 쪽 새 파일로 옮긴다. 예: `sonic_navigation_mount.py`. 승인 파일의 `mount` 문자열과 harness 상수도 함께 바꾼다.
- **추천: (b)**. 지워진 녹화 모듈을 되살리지 않아도 된다. 마운트 값이 SONIC 코드 옆에 있게 된다. 승인 파일 문자열은 한 번만 바꾸면 된다. -&gt; upstream 방식을 최대한 따르자



### D8. 경로 계획기(global planner) 충돌

- **현황**:
  - fork는 "경로가 없는 목표를 3초 동안 들고 0.5초마다 다시 계획"하는 동작을 추가했다(`_no_path_since`).
  - upstream은 같은 코드를 plan ID를 쓰는 비동기 계획으로 다시 썼다.
  - PR #37이 이미 fork 동작을 upstream 구조에 옮겨 두었다. 그 뒤 upstream의 이 파일은 바뀌지 않았다.
- **선택지**:
  - (a) PR #37의 해결본을 쓴다. 테스트 파일 `test_global_planner.py`와 `test_controllers.py`도 함께 가져온다.
  - (b) 새로 다시 옮긴다.
- **추천: (a)**. PR #37에서 두-호스트 시뮬레이션 101개를 통과한 버전이다. -&gt; (b) 사용

### D9. CI 설정(`.github/workflows/ci.yml`)

- **현황**: fork는 upstream과 다른 CI 정책을 쓴다. 차이는 action 버전 고정, self-hosted runner 미사용, ARM과 macOS 빌드 게이트, libturbojpeg 설치다. upstream이 이 파일에서 바꾼 것은 다음과 같다.
  - PR 설명 형식 검사 job 추가 (#5554)
  - 테스트 시간 한도 45분 (#5609)
  - bake 관련 cargo 캐시 제거 (#5652)
  - gateway 관련 수정
- **선택지**:
  - (a) fork 파일을 유지하고, bake 관련 단계만 upstream처럼 지운다.
  - (b) upstream 파일로 바꾸고 fork 정책을 다시 적용한다.
- **추천: (a)**. PR 설명 검사는 fork PR 본문 형식과 맞지 않을 수 있으므로 넣지 않는다. -&gt; (b) upstream을 따른다

### D10. 그 밖에 fork에 영향이 있는 upstream 변경 (확인만 필요)


| upstream 변경                                       | fork 영향                                        | 할 일                                                |
| ------------------------------------------------- | ---------------------------------------------- | -------------------------------------------------- |
| rerun 선택 의존성 (#5613)                              | `rerun_view.py`, `g1_rerun.py` 등이 rerun을 쓴다    | 워크스테이션 설치에 `visualization` extra를 넣는다. README에 적는다 |
| Ultralytics 선택 의존성 (#5592)                        | fork의 `unitree_g1_detection.py`는 upstream이 지웠다 | 없음                                                 |
| legacy skill 시스템 제거 (#5636)                       | fork SONIC·팔 skill은 새 `@skill` 방식을 쓴다          | 테스트로 확인                                            |
| TfModule 지역 frame 이름공간, 빌드 때 tf 트리 검사 (#5296)     | SONIC peer 그래프의 tf(sensor receiver, PointLio)  | 시뮬레이션 101개 시험으로 확인                                 |
| 코드 옆에 쓰지 않기 (#5586)                               | 로그 위치가 바뀔 수 있다. SONIC harness는 출력 경로를 직접 정한다   | 확인만                                                |
| fork의 `GlobalConfig.module_rpc_namespace`(PR #36) | upstream에는 없다. `zenoh_shm` 옆에 그대로 남는다          | 유지                                                 |


## 3. 시험 계획 (결정 후)

1. 단위 테스트를 돌린다: `pytest dimos/robot/unitree/g1 dimos/core dimos/navigation dimos/mapping`
2. 두-호스트 시뮬레이션 101개를 돌린다. h100 서버 docker에서 하며, 엔진 profile은 기존과 같다.
3. pc2_222 하드웨어로 확인한다. D2를 (a)로 고르면 반드시 해야 한다.
   - 이미지를 다시 빌드한다(CycloneDDS 11).
   - `--check-only`
   - `idle`, `operator_stop`, `forward_020`
4. 위 세 가지를 통과하면 동기화 PR을 연다. 그다음 frontier 작업(PR #37)을 그 위에 다시 올린다.

## 부록 A. 시험 병합의 텍스트 충돌 9곳


| 파일                                                                                                       | 관련 결정             |
| -------------------------------------------------------------------------------------------------------- | ----------------- |
| `.github/workflows/ci.yml`                                                                               | D9                |
| `dimos/mapping/ray_tracing/rust/Cargo.toml`                                                              | D4                |
| `dimos/navigation/go2/replanning_a_star/global_planner.py`                                               | D8                |
| `dimos/robot/all_blueprints.py`                                                                          | 다시 생성             |
| `dimos/robot/unitree/g1/blueprints/primitive/unitree_g1_sonic_navigation_{pc2,pc2_agentic,peer}.py` (3개) | D5                |
| `dimos/robot/unitree/g1/system_prompt.py`                                                                | D6                |
| `uv.lock`                                                                                                | 다시 생성 (`uv lock`) |


## 부록 B. 텍스트 충돌 없이 깨지는 곳


| upstream이 지우거나 옮긴 것                                                     | 아직 쓰는 fork 파일                                  | 관련 결정                  |
| ----------------------------------------------------------------------- | ---------------------------------------------- | ---------------------- |
| `g1/g1_tf_publisher.py` 삭제                                              | SONIC 10곳                                      | D7                     |
| `g1/system_prompt.py` 삭제                                                | 팔 agentic blueprint 2개, 팔 skill 테스트 2개         | D6                     |
| `g1/wholebody_connection.py` → `effectors/low_level/groot_wholebody.py` | `test_sonic_navigation_graph.py`               | import 경로만 고친다         |
| `blueprints/primitive/unitree_g1_primitive_no_nav.py` 삭제                | `dimos/hardware/sensors/camera/test_module.py` | upstream 쪽 테스트 정리를 따른다 |


## 부록 C. 시험 병합 테스트의 실패 18개


| 실패                               | 개수  | 원인                                                                                                          | 병합 문제인가                                                         |
| -------------------------------- | --- | ----------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------- |
| `dimos/mapping/occupancy/test_*` | 14  | upstream LFS 파일을 내려받지 못함. upstream LFS는 이제 인증이 필요하다                                                         | 아니다(이 컴퓨터의 환경 문제)                                               |
| `test_module_reloading`          | 1   | fork main에서도 같은 방식으로 실패한다                                                                                   | 아니다(원래 있던 문제)                                                   |
| `test_build_native_modules` 3개   | 3   | 병합이 아직 커밋되지 않았다. 그래서 새 파일이 `HEAD`에 없고, Rust module이 고정한 공유 코드(`dimos-module @ 294473c590`)가 `HEAD`의 코드와 다르다 | 커밋한 뒤 다시 확인한다. 그래도 남으면 `bin/relock-shared-flakes`를 실행하고 다시 커밋한다 |


SONIC과 G1 테스트(`dimos/robot/unitree/g1`)는 import 경로 1곳을 고친 뒤 모두 통과했다.
