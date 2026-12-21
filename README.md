# unist_orchard_simulation

[현장 주행 기록 보관소](https://github.com/2026-BTS-UNI-Car/data_backup) · [LiDAR·IMU 지도 정합 재현](tools/recorded_mapping/README_KO.md)

[현장 ESP32-S3 펌웨어 소스와 빌드 설정](firmware/field_esp32_s3/README_KO.md)

과수원 로버가 **행간 하나를 따라가 열 끝에서 서는 자율주행** 소프트웨어와 그 시뮬레이션 환경입니다.
차(Jetson)에서 도는 자율 실행기 코드를 빠른 SIM과 Gazebo 3D 스택이 그대로 돌립니다. 실행기는 지도 없이 매 순간 2D LiDAR와 IMU로 양쪽 나무 줄을 찾아 그 가운데를 따라갑니다.

| SIM: Gazebo 과수원 한 행 (10배속) | 실차: 2026-11-20 과수원 100 m 열 (20배속) |
|---|---|
| ![Gazebo 과수원에서 한 행을 따라가는 차량 카메라](docs/assets/video/row_follow_wf17_user_10x.gif) | ![과수원 100 m 열을 자율로 달린 차량 카메라](docs/steering/figures/orchard_1120/run_1626_camera_20x.gif) |
| [SIM · 자리값] Gazebo 과수원 한 행을 열 끝(33.2 m)까지 달린 차량 카메라 | [현장 기록 · 2026-11-20] 사과 2행 자율주행(98 m, 337 s)의 차량 카메라 |

표지: **[현장 기록]** 실행기가 스스로 잰 값(참값 없음) · **[SIM · 자리값]** 조향 장치 값 대부분이 자리값인 시뮬레이션 결과 · **[도식]** 설명 그림.

## 차량

| 항목 | 내용 |
|---|---|
| 차체 | 어린이용 4륜 전동차 개조, 앞바퀴 조향, 휠베이스 0.657 m |
| 조향 | 일반 DC 모터 + 직결 가변저항, ESP32-S3 안에서 위치 루프 |
| 계산 | Jetson Orin Nano (실행기, 대시보드) |
| 센서 | RPLIDAR S2 (지면 약 0.6 m), BNO085 IMU, u-blox F9P GNSS, UVC 카메라. 휠 엔코더 없음 |

## 결과

| 무엇 | 결과 | 표지 |
|---|---|---|
| 과수원 자율주행 (2026-11-20) | 18번 출발, 약 772 m. 10번이 열 끝까지 감(사과 2행 100 m ×5, 배 1행 40 m ×5). 조향 가운데를 옮긴 뒤 끝까지 간 9번: 횡 오차 RMS 2.6~6.4 cm(모은 값 3.59 cm), ±10 cm 안 98.4 % | 현장 기록 |
| 실내 복도 사선 출발 (2026-11-19) | 18~22° 비스듬히 출발, 기존 설정 7번 중 5번이 6.8~13.6 m(중앙 12.3 m)에서 정착 | 현장 기록 |
| 줄자 대조 | 실행기 통로 폭 − 줄자 폭: 사과 −3.3 cm, 배 −7.5 cm | 현장 기록 |
| 가운데 찾기 개선: 복도 | 정착 거리 중앙 16.2 → 5.2 m, 미정착 53 → 7 / 130 런 | SIM · 자리값 |
| 가운데 찾기 개선: 과수원 | 정착 거리 중앙 사과 6.8 → 3.2 m, 배 6.2 → 3.4 m, 옆 미끄러짐 2배에서 8.6 → 3.0 m, 7.1 → 3.1 m | SIM · 자리값 |
| SIM 열 추종 | 빠른 SIM 15/15 합격(횡 RMSE 0.029~0.055 m), Gazebo 4/4(0.021~0.039 m) | SIM · 자리값 |

정착: |방향 오차| < 2°, |옆 오차| < 0.10 m가 2 m 이어진 첫 지점까지 달린 거리. 개선 설정은 SIM에서 고른 값이며 차에는 아직 넣지 않았습니다. 상세: [가운데 찾기 개선](docs/steering/CENTRE_STUDY_KO.md).

![가운데를 찾는 데 달린 거리, 기존 대 개선](docs/assets/diagrams/centre_results_summary.png)

[SIM · 자리값] 가운데를 찾는 데 달린 거리(작을수록 좋음). 맨 위 한 줄만 11/18~19 현장 기록(실행기 추정)

## 사선 출발

| 복도, 11/19 02:33 출발 자세 (위: 기존, 아래: 개선, 4배속) | 과수원 사과 2행, 출발 −10° · −0.50 m (5배속) |
|---|---|
| ![복도 사선 출발 기존 대 개선](docs/assets/video/corridor_0233_turned_top_base_vs_final_4x.gif) | ![사과 2행 사선 출발 기존 대 개선](docs/assets/video/apple_turned_fsim_base_vs_final_5x.gif) |
| [SIM · 자리값] 빠른 SIM 위에서 본 모습. 개선은 3.97 m에서 정착, 기존은 이 run 안에서 정착하지 못함 | [SIM · 자리값] 빠른 SIM, 11/20 주행에 맞춘 조향 모형. 정착 8.5 m 대 4.9 m |

| 사과 2행, 옆 미끄러짐 2배, 출발 +20° (5배속) | Gazebo 3D, 차량 카메라 시점, 출발 +0.35 m · +20.6° (4배속) |
|---|---|
| ![미끄러짐 2배 사선 출발 기존 대 개선](docs/assets/video/apple_slip2_turned_fsim_base_vs_final_5x.gif) | ![Gazebo 차량 카메라 사선 출발 기존 대 개선](docs/assets/video/apple_turned_camera_base_vs_final_4x.gif) |
| [SIM · 자리값] 정착 8.6 m 대 2.4 m | [SIM · 자리값] 왼쪽 기존, 오른쪽 개선. 두 run 모두 약 11 m에서 SIM 스택 문제(브리지 `steering_feedback_stale`)로 멈춤 |

## 3D 세계

2026-11-19 복도와 2026-11-20 과수원 두 행을 그날의 LiDAR 기록으로 만든 Gazebo 세계입니다. LiDAR 높이 띠(0.25~0.90 m) 안은 기록 래스터와 칸 단위로 같고, 그 밖의 수관·덕·건물은 가정한 모양입니다.

| 사과 2행 (100 m) | 배 1행 (40 m, 덕 구조) | 실내 복도 |
|---|---|---|
| ![사과 2행 3D 세계](docs/assets/world/apple_row2_world_sheet.jpg) | ![배 1행 3D 세계](docs/assets/world/pear_row1_world_sheet.jpg) | ![복도 3D 세계](docs/assets/world/corridor_world_sheet.jpg) |
| [SIM · 자리값] | [SIM · 자리값] | [SIM · 자리값] |
| ![사과 2행 곧게 가는 추격 시점](docs/assets/video/apple_row_straight_chase.gif) | ![배 1행 곧게 가는 추격 시점](docs/assets/video/pear_row_straight_chase.gif) | ![복도 곧게 가는 추격 시점](docs/assets/video/corridor_straight_chase.gif) |
| [SIM · 자리값] 곧게 가는 추격 시점 12 s, 2배속 | [SIM · 자리값] 12 s, 2배속 | [SIM · 자리값] 10 s, 2배속 |

## 동작 방식

```mermaid
flowchart LR
  LI["2D LiDAR /scan 10 Hz"]
  IM["IMU 33 Hz"]
  GN["GNSS (기본 꺼짐)"]
  subgraph EXE["실행기 row_executor (20 Hz)"]
    EST["통로 추정<br/>횡오차 · 방향 오차 · 열 끝"]
    CTL["제어기 row_follow<br/>목표 조향각 · duty"]
    GRD["보호 장치<br/>정지 · 래치"]
  end
  BR["조향 브리지"]
  MCU["ESP32-S3<br/>조향 위치 루프 · 구동 PWM"]
  ACT["조향 DC 모터 + 가변저항<br/>구동 모터"]
  DB["대시보드<br/>시작 · STOP · heartbeat"]
  LI --> EST
  IM --> EST
  GN -.-> EST
  EST --> CTL
  CTL --> GRD
  GRD -->|"drive 10 Hz"| BR
  BR -->|"직렬"| MCU
  MCU --> ACT
  DB --> EXE
```

[도식] SIM에서는 센서와 차체가 Gazebo(또는 빠른 SIM의 플랜트)로, 보드가 펌웨어 흉내로 바뀝니다. 실행기는 참값을 읽지 않습니다.

```text
row_executor (20 Hz)
├── 추정 (sim/ubts/closed_loop/estimator.py)
│   ├── 움직임: LiDAR 키프레임 ICP + 자이로 적분
│   ├── 통로: 양쪽 나무 줄에 공통 기울기 직선 두 개 → 가운데선, 옆 오차 d, 방향 오차 e_ψ, 폭
│   └── 열 끝: 앞쪽 나무 줄이 끊기는 거리
├── 조향 (sim/ubts/closed_loop/steer_control.py, row_follow)
│   ├── 순수 추종: y_L = −k_d·d + k_ψ·L_d·sin e_ψ,  κ = 2·y_L / L_d²,  δ = atan(L·κ) + δ_trim
│   ├── 전방 주시: L_d = max(L0, min(Lmax, L0 + T_L·v))
│   ├── 확보 단계 일정 (선택): 오차가 크면 L_d → acquire_lookahead_m, k_ψ → acquire_k_psi
│   ├── 영점 보정 trim: 시간 기준 적분, ±3°
│   └── 다듬기: ±12° 추종 한계, 0.25 s 필터, 변화율 한도, 출발 전 정렬(ALIGN)
├── 속도: 상한(제어 지연, 장애물, 곡률, 횡오차, 열 끝 접근)의 최솟값 → duty = 구동 표 역함수 + PI
└── 정지: 열 끝, 거리 한도, 장애물, 센서 낡음, 운영자 신호 끊김, 조향 추종 실패, STOP
```

## 제어기 설정

| 값 | 기존 (2026-11-20 현장) | 개선 (SIM에서 고름) |
|---|---|---|
| `lookahead_base_m` / `lookahead_max_m` | 2.5 / 4.0 m (L_d 2.75~3.1 m) | 1.5 / 1.5 m |
| `k_psi` | 1.0 | 2.0 |
| `acquire_lookahead_m` / `acquire_k_psi` | 0 (꺼짐) | 1.0 m / 2.0 |
| `k_d`, `lookahead_per_speed_s`, `trim`, `steer_follow_limit_deg` | 1.0, 1.25 s, 0.05 rad/(m·s) ±3°, 12° | 같음 |

![무엇을 바꿨나: 전방 주시 거리와 방향 이득](docs/assets/diagrams/centre_what_changed.png)

[도식] 전방 주시와 방향 이득, 기존 대 개선 대 수치만 바꾼 대안

| 비교 (복도 SIM 80 런) | 정착 중앙 | 조향 명령 변화량 |
|---|---|---|
| 기존 | 14.9 m | 36 mrad/m |
| 수치만 바꾼 대안 (L_d 1.0 m 고정, `k_psi` 2) | 5.2 m | 85 mrad/m |
| 개선 (확보 단계 일정) | 5.1 m | 64 mrad/m |

## 저장소 구조

```text
unist_orchard_simulation/
├── tools/
│   ├── row_executor/        자율 실행기 (실차와 SIM 공용), 현장 조정 파일, vendor 사본
│   ├── field_scenarios/     11/19 복도 · 11/20 과수원 세계 생성, 출발 자세, 맞춘 조향 모형
│   ├── steer_sim/           저장소 검사, 자산 · vendor 도구
│   ├── field_records/       현장 녹화를 실행기 값과 맞춰 보는 도구
│   └── field_eval/          오프라인 평가
├── sim/ubts/
│   ├── closed_loop/         통로 추정기, 열 추종 제어기
│   └── steering/            차량 프로필, 조향 · 구동 모델, 빠른 SIM, Gazebo 노드, 펌웨어 흉내, 평가
├── firmware/ubts_steer_v3/  SIM용 MCU 펌웨어
├── dashboard/, dashboard_sim/
├── docker/, compose.ubts-steer*.yaml   Gazebo 스택
└── docs/                    문서와 그림 (색인: docs/README_KO.md)
```

## 실행

```bash
# 저장소 검사 (Docker 없음)
python -I tools/steer_sim/check_pins.py
python -I tools/steer_sim/check_assets.py

# 빠른 SIM 열 추종 (Python 3.10+, numpy, PyYAML, C++ 컴파일러)
export UBTS_STEER_BUILD_DIR=<빌드 폴더>
cd sim/ubts && python -B -m steering.safety_scripts.follow_realdims --out <결과 폴더> --parts matrix --only nominal
```

```bash
# Gazebo 스택 (Docker Desktop + WSL2, 메모리 약 6 GiB) — 브라우저 http://127.0.0.1:18090
UBTS_STEER_SCENE=w1_force docker compose -p ubts-steer -f compose.ubts-steer.yaml \
  -f compose.ubts-steer.measured.yaml --profile executor up -d
docker exec -it ubts-steer-executor-1 python3 -B -m steering.exec_run start   # 한 행 자율주행, Ctrl-C = STOP
UBTS_STEER_SCENE=w1_force docker compose -p ubts-steer -f compose.ubts-steer.yaml --profile executor down -t 20
```

```bash
# 실내 복도 · 과수원 시나리오 (tools/field_scenarios, 상세: tools/field_scenarios/README_KO.md)
export UBTS_STEER_BUILD_DIR=<빌드 폴더>
python -I -B tools/field_scenarios/field_sim.py list
python -I -B tools/field_scenarios/field_sim.py run --world corridor --corridor-run 0233 --controller final --out <결과 폴더>/c0233
python -I -B tools/field_scenarios/field_sim.py run --world apple --h0 -20 --lat0 0.5 --row-len 44 --model Pf --controller base --out <결과 폴더>/apple
python -I -B tools/field_scenarios/field_sim.py grid --world pear --model Pf --controller base final --seeds 0 1 2 --out <결과 폴더>/pear_grid
python -I -B tools/field_scenarios/make_gz_worlds.py --out <빌드 폴더>/worlds      # Gazebo 세계 (사과, 배, 복도)
```

## 문서

- [자율주행 알고리즘](docs/AUTONOMY_ALGORITHM_KO.md): 수식, 기법 이름, 매개변수, 코드 위치
- [가운데 찾기 개선](docs/steering/CENTRE_STUDY_KO.md): 원인, 바꾼 것, 벤치마크
- [시뮬레이션 환경과 평가 방법](docs/SIMULATION_KO.md), [시스템 참고](docs/SYSTEM_REFERENCE_KO.md), [현장 조정 파일](docs/steering/FIELD_TUNING_KO.md)
- 현장 결과: [과수원 2026-11-20](docs/steering/ORCHARD_1120_RESULT_KO.md), [실내 복도](docs/steering/FIELD_CORRIDOR_20261119_KO.md), [줄자 대조](docs/steering/ORCHARD_MEASURED_KO.md), [자율주행 33번 통합 분석](docs/steering/AUTONOMY_RUNS_ANALYSIS_KO.md), [명령·측정·한도 시계열](docs/steering/TIMESERIES_KO.md)
- [SIM 검사 결과 전체](docs/RESULTS_KO.md), [하드웨어](docs/HARDWARE_KO.md), [문서 색인](docs/README_KO.md)

## 한계

- 현장 기록은 실내 복도 하룻밤과 과수원 하루(두 행)뿐이고, 현장의 횡 오차·거리·속도는 실행기의 자체 추정입니다.
- 끝까지 간 현장 주행은 모두 입력한 열 길이의 거리 한도에서 섰습니다. LiDAR로 열 끝을 보고 선 적은 없습니다.
- 조향 장치 사양과 SIM 차량 값 대부분은 자리값입니다. 개선 설정은 현장에서 확인하지 않았고, 사선 출발에서 조향 명령이 약 3배 바빠집니다.
- 되밀림이 있는 조향 모형에서 큰 사선 출발 하나가 `steering_not_following` 보호에 걸립니다(펌웨어가 유지를 취소한 뒤 같은 목표를 다시 보내지 않음).
- 2026-11-20의 브리지 오류 7번과 Jetson 재시작 1번은 원인을 확정하지 못했습니다. GNSS는 RTK FIXED를 가르지 못해 실차에서 보정을 쓸 수 없습니다.

## 라이선스

Apache-2.0 ([`LICENSE`](LICENSE)). 원본 프로젝트(pathcmd95/orchard-rover)와 제3자 구성요소 고지는 [`NOTICE`](NOTICE), [`third_party/README.md`](third_party/README.md)에 있습니다.
