# 현장 세 곳의 SIM 시나리오 (`tools/field_scenarios/`)

2026-11-19 실내 복도 시험과 2026-11-20 과수원 두 열(사과 2행 100 m, 배 1행 40 m)을 레포에서 다시 만들어 달려 보는 도구다.
곧게 놓은 출발, 현장 run과 같은 출발, 틀어 놓은(비스듬한) 출발을 빠른 SIM(T1 리그)과 Gazebo 스택 두 곳에서 돌린다.

- **결과는 모두 자리값 기반 SIM 결과다. 현장 성능이 아니다.** 세계는 현장 LiDAR 기록에서 끌어낸 2D 래스터와 가정한 3D 모양이고, 물리적 참값이 아니다.
- **조향 모형 값은 차에서 잰 값이 아니다.** SIM의 기존 설정이 11/19 복도나 11/20 과수원 실행기 기록과 비슷하게 달리도록 SIM 안에서 고른 자리값이다([`data/steer_models.json`](data/steer_models.json)).
- 조향 모터는 일반 DC 모터다. 가변저항은 조향축에 바로 붙어 있고(벨트 없음), 위치 루프는 ESP32-S3 안에서 닫힌다. Jetson은 목표 조향각만 보낸다.
- 이 도구는 2026-11-27~29 가운데 찾기 연구(복도 원인 분석, 과수원 틀어 놓은 출발 비교, 조향 모형 맞춤)의 틀을 옮긴 것이다. 연구 결론은 [`docs/steering/CENTRE_STUDY_KO.md`](../../docs/steering/CENTRE_STUDY_KO.md)에 있고, 연구 원본 기록은 저장소 밖 `<runs>/centre_study_1127/`에 있다(경로 자리표시: [`docs/steering/PATHS_KO.md`](../../docs/steering/PATHS_KO.md) 0절).

## 0. 무엇이 있나

새로 클론한 뒤 [시나리오 입력 묶음](https://github.com/2026-BTS-UNI-Car/data_backup/releases/tag/field-scenario-inputs-20261222)을 받아 `tools/field_scenarios/`에 풉니다. 묶음의 최상위 폴더는 `data/`입니다. 팀 저장소 접근 권한이 필요합니다.

```bash
tar -xzf field-scenario-inputs.tar.gz -C tools/field_scenarios
python -I -B tools/field_scenarios/field_sim.py list
```

파일 SHA-256: `79d6069473a06d50a711441b153722a1490989af31ee3b44ce40492f330befd0`.
입력 묶음은 지역 좌표 래스터와 모형 설정을 담습니다. 센서 원본은 녹화별 Release에 있습니다.

| 파일 | 내용 |
|---|---|
| `data/apple_row2_spec.json`, `data/pear_row1_spec.json` | 과수원 세계 명세: 줄자로 잰 것(열 길이·폭), 11/20 LiDAR 누적에서 끌어낸 것(줄 축, 잎 반사, 줄기, 구조물, 끝), 가정한 것. 항목마다 출처 꼬리표 |
| `data/<세계>_meta.json`, `data/<세계>_classes.pgm.gz` | 5 cm 래스터(발행본)와 그 틀, SHA-256, 실행기 회랑 설정 |
| `data/apple_row2_foliage_reflectance.pgm.gz` | 사과 줄 잎의 반사 확률 층(현장 유도) |
| `data/corridor_1119.pgm.gz`, `.yaml`, `_map.json` | 02:33 run의 녹화 스캔으로 다시 만든 복도 래스터, 만든 방법, 현장 run 10개의 출발 자세(지도에 맞춘 값) |
| `data/steer_models.json` | 조향 모형 `ground`, `Pf`, `Pf_slow`, `Pf_fast`(자리값)와 출처, 맞춘 점수, 맞지 않는 점 |
| `data/scenarios.json` | 현장 run 조건(조율값, 실행기 설정, 출발 자세, 입력한 열 길이), 틀어 놓은 출발 격자, 제어기 묶음, 지표 정의 |
| `field_data.py` | 위 자료를 읽고 SHA-256을 확인한다. 출력 폴더가 저장소 밖인지 본다 |
| `field_sim.py` | 빠른 SIM 시나리오(4절): 실제 실행기·추정기·row_follow·브리지·SMOOTH r5 펌웨어 + 현장 래스터 + 조향 모형 |
| `rasterise.py` | 명세에서 래스터를 다시 그린다(`check`: 발행본과 같은지, `write`: 다른 seed로 저장소 밖에) |
| `make_gz_worlds.py` | Gazebo 세계 생성기(5절). 메시·무늬·SDF 조각·MANIFEST를 저장소 밖 빌드 폴더에 만든다 |
| `gz_figures.py` | 만든 세계를 위에서 본 그림(전체 범위, '상세')과 단면 그림 |
| `gz_splice.py` | 스택 장면 만들기(`stack`), 차 자세 놓기(`pose`), 호스트 시험(`splice`) |
| `gz_field_views.py`, `run_views.sh` | 정지 사진과 짧은 추격 영상(6절) |
| `compose.field_scenarios.yaml`, `run_turned_start.sh`, `gz_cam_grab.py`, `gz_truth_metrics.py` | Gazebo 스택 폐루프 틀어 놓은 출발과 카메라·참값 기록, 참값 지표(7절) |
| `compose.exec_from_repo.yaml` | 이 체크아웃의 실행기 코드를 옛 이미지에서 돌리는 덮어쓰기(7.3절) |
| `tests/test_field_scenarios.py` | 가벼운 시험 14개(Docker·Gazebo·네이티브 빌드 없음) |

세계 id는 `apple_row2`, `pear_row1`, `corridor_1119`이다. 빠른 SIM에서는 `apple`, `pear`, `corridor`로 부른다.
생성한 Gazebo 세계(메시 합계 사과 약 30 MB, 배 8 MB, 복도 2.3 MB)는 저장소에 넣지 않는다. 필요할 때 저장소 밖 빌드 폴더에 만든다.

## 1. 세계: 무엇을 재고, 끌어내고, 가정했나

| 항목 | 사과 2행 | 배 1행 | 복도 |
|---|---|---|---|
| 잰 것 | 줄자 열 길이 100 m, 폭 21곳 | 줄자 40 m, 폭 11곳 | 없음 |
| 끌어낸 것 | 11/20 5 run의 LiDAR 누적: 줄 축(가는 선), 잎 반사 층, 기둥, 구조물, 줄 끝(왼 101.25 / 오 99.25 m) | 같은 방법: 줄기 중심·반지름, 틈(왼쪽 32.3~36.3 m), 줄 끝 | 02:33 run 한 번의 스캔 정합으로 그린 벽·문틈·끝 벽·작은 물체 |
| 가정한 것 | 수관 높이와 모양, 나무 간격, 기둥 높이, 철선, 바깥 줄, 건물·숲, 평평한 바닥 | 줄기 높이, 가지, 덕(2.05 m), 비닐 자루, 바깥 줄, 평평한 바닥 | 벽 높이 2.6 m, 걸레받이, 타일 바닥 |

- **LiDAR 높이 띠(0.25~0.90 m) 안에는 2D 래스터만 있다.** 반사 칸마다 5 cm 각기둥을 띠 높이로 세웠다. 그래서 Gazebo 스택의 Embree LiDAR가 빠른 SIM 래스터와 같은 것을 본다(5절 검사). 띠 밖 3D 모양은 모두 가정이고 카메라 장면의 겉모습만 따랐다. LiDAR 높이는 측정 프로필 0.55 m, 현장 문서 0.57 m다.
- 띠를 가로지르는 먼 풍경은 차가 갈 수 있는 곳에서 32 m 넘게 떨어뜨렸다(LiDAR 최대 30 m 밖).
- **좌표.** 과수원: s = 열 방향(0 = 11/20 run 다섯 출발점의 중앙값), d = 왼쪽 +(0 = 실행기 통로 가운데선). 복도: x = 복도 방향(0 = 02:33 run 출발점), y = 두 벽 선의 가운데에서 왼쪽 +. Gazebo 세계 좌표는 x = s, y = d다.
- **방향 부호.** `h0`는 실행기의 방향 오차다(+ = 코가 열 축 오른쪽). 차를 놓는 각(Gazebo `heading`, T1 리그 yaw)은 −h0이다(코 왼쪽 +). 예: 옆 +0.35 m, 코 왼쪽 20.6°는 `h0` −20.6이다.
- **바닥 변형(Gazebo).** `flat`(마찰 1.0), `lowmu`(0.6), `rough`(통로에 완만한 요철 + 0.6), 복도 `closed`(문판을 띠 안까지 채운 영상용 변형). 모두 가정값이다. 빠른 SIM의 차체는 운동학 모형이라 마찰 변형이 없다.

## 2. 조향 모형 (자리값, 빠른 SIM 전용)

`front_steer_v2_1_field_20261117` 프로필(SMOOTH r5 펌웨어) 위에 덮어쓰는 값이다. 정확한 값은 [`data/steer_models.json`](data/steer_models.json)에 있다.

| 모형 | 바탕 | 놀이 | 조향 속도 | 효율 | 영점 잔차 | 구동 배율(사과 / 배) | 맞춘 곳 | 맞춤 점수 사과 / 배 |
|---|---|---|---|---|---|---|---|---|
| `ground` | 11/19 펌웨어 값, 시작 PWM 12 / 22 % | 2° | 45 °/s | 0.6 | −3.5° | 0.745 / 0.745 | 11/19 복도(조향 사슬 재생) | 4.49 / 2.96 |
| `Pf` | `ground` | 0° | 80 °/s | 0.8 | −0.7° | 0.68 / 0.78 | 11/20 과수원(두 세계 타협) | 1.08 / 0.87 |
| `Pf_slow` | `ground` | 0.25° | 80 °/s | 0.7 | −0.7° | 0.68 / 0.78 | 배에 가장 맞음 | 1.60 / 0.43 |
| `Pf_fast` | `ground` | 0° | 80 °/s | 1.0 | −0.7° | 0.68 / 0.78 | 사과에 가장 맞음 | 0.57 / 1.43 |

- 맞춤 점수는 9개 양(6 m 뒤 옆·방향 RMS, 조향 명령 sd, 0.01~0.06 Hz 띠, 명령→측정 지연, 잔차, trim 폭, 명령 평균, 옆 평균)의 z RMS다. 낮을수록 현장 실행기 기록과 가깝다. `Pf` 계열은 가변저항 잡음 2 count, LiDAR 잡음 0.03 m, 프로필의 곡률 떠돎·옆 미끄러짐을 쓴다.
- 복도는 `ground`가 맞춘 모형이다(빠른 SIM 기본값). 과수원 기본값은 `Pf`다. 복도의 구동은 02:33 run에서 잰 duty→속도 표(배율 1)를 쓰고, 과수원은 11/20 조율값의 속도표 × 구동 배율을 쓴다.
- 맞지 않는 점: 한 모형으로 두 세계를 함께 맞추지 못한다(현장은 배가 사과보다 1.4~1.6배 더 흔들림). 사과 옆 RMS가 1.45배 크다. 배의 오른쪽 치우침(−2.1 cm), run마다 다른 곧게 가는 명령, 0.3~2 Hz 떨림의 절반은 재현되지 않는다. 놀이는 차에서 잰 적이 없다.
- **Gazebo 스택에는 이 모형이 들어가지 않는다.** 스택은 compose 파일의 측정 치수 프로필(`front_steer_v1_spec_20261116`, ABS-HOLD-8 펄스 유지)로 돈다.

## 3. 출발 조건과 제어기 ([`data/scenarios.json`](data/scenarios.json))

| 묶음 | 내용 |
|---|---|
| 복도 현장 run 10개 | `0133` … `0235`. 지도에 맞춘 출발 자세, 첫 측정 조향각, 그 run의 조율값·실행기 설정, 입력한 열 길이, 02:00 전 run의 duty 40 % 상한. `0235`는 반대 방향. 연구의 E1 묶음은 입력 열 길이 없이 돌렸다(`--row-len 0`, `0235`만 18 m) |
| 복도 틀어 놓은 출발 | 02:33 run 설정, 방향 가드 30°, 입력 열 길이 없음(끝 벽에서 섬), 출발 조향 0. 연구 격자 E2: h0 ±5·10·15·20·25° × 옆 −0.6·−0.3·0·0.3·0.6 m(50개) |
| 과수원 현장 출발 11개 | 11/20 run의 첫 틱 추정값(옆, 방향)과 세계 등록 s, 입력한 열 길이. 15:23은 조향 가운데를 옮기기 전 run이다 |
| 과수원 틀어 놓은 격자 | 세계마다 24개: h0 ±5·10·20° × 옆 −0.5·0·0.5 m(18), 작은 출발 ±3° × ±0.08 m(4), 현장 같은 출발 2개(사과 16:26·16:35, 배 17:08·17:13). 사과는 앞 44 m(입력 44 m, 거리 한도 42 m), 배는 40 m 전부 |
| Gazebo 틀어 놓은 출발 | 실내 시험과 같은 자세: `h20_left` (+0.35 m, 20.6°), `h17_right` (−0.19 m, −16.6°), `lat08` (+0.79 m, −11.4°). 각은 차를 놓는 각(코 왼쪽 +) |

| 제어기 | 값 |
|---|---|
| `base` (기존 설정) | 전방 주시 2.5 / 4.0 m(속도 항 1.25 s), `k_psi` 1, `k_d` 1, trim 0.05 rad/(m·s)·±3°, 추종 한계 12°. 과수원에서는 11/20 속도 입력 설정(`speed_window_s` 1.5, `overspeed_confirm_s` 0.3)도 함께 |
| `final` (추천 설정) | `base` + 전방 주시 1.5 / 1.5 m, `k_psi` 2 + 확보 일정 `acquire_lookahead_m` 1.0, `acquire_k_psi` 2, 3° / 0.10 m, `acquire_e0` 0.33, `acquire_release_m` 1.5(`sim/ubts/closed_loop/steer_control.py`) |
| `field` | 덮어쓰기 없음. 그 run의 조율 파일만 쓴다(복도 현장 run 재현용) |

- 과수원 속도 법칙은 기본이 `field`다. 조율값 `loop_fixed_s`를 올려 SIM의 속도 상한이 11/20 현장 값(τ 사과 0.476 s, 배 0.4015 s)과 같게 한다. `--speed sim`이면 SIM 자체 값이다.
- 지표(SIM 참값, 평가 전용): **첫 진입** = |옆| < 0.20 m이고 |방향| < 4°인 첫 지점, **엄격 정착** = |옆| < 0.10 m이고 |방향| < 2°가 2 m 이어진 첫 지점, 느슨 정착 = 0.15 m / 3°. 거리는 첫 주행 틱부터 달린 참 경로다.

## 4. 빠른 SIM(T1 리그)으로 돌리기

한 프로세스, 한 SIM 시계에서 실제 실행기 코드가 돈다. Docker가 필요 없다. 같은 조건·모형·seed·플랫폼·네이티브 빌드면 결과가 같다.

가상 GNSS 비교는 같은 필드 입력으로 `gps_field_sim.py`를 사용합니다. `G0`(끔), `G1`(일반 GPS), `G2`(상시 RTK), `G3`(차폐 RTK), `G2J`(오측위)를 지원합니다.

```bash
python -I -B tools/field_scenarios/gps_field_sim.py --world pear --gps G2 --heading 10 --lateral 0.5
```

준비(저장소 맨 위에서):

```bash
python -m pip install numpy scipy pyyaml                  # T1 리그가 쓰는 것
export UBTS_STEER_BUILD_DIR=<저장소 밖 빌드 폴더>          # 네이티브 펌웨어 세션을 처음 한 번 빌드한다
export UBTS_STEER_CXX=<g++>                                # Windows에서만: MinGW 등의 g++ (docs/steering/T1_RIG_KO.md)
python -I -B tools/field_scenarios/field_sim.py list      # 세계, 모형, 제어기, 현장 run, 격자
```

한 run:

```bash
# 배 1행, 옆 +0.5 m·h0 +10°(코 오른쪽 10°), Pf, 기존 / 추천 설정
python -I -B tools/field_scenarios/field_sim.py run --world pear --h0 10 --lat0 0.5 --controller base --out <저장소 밖>/pear_base
python -I -B tools/field_scenarios/field_sim.py run --world pear --h0 10 --lat0 0.5 --controller final --out <저장소 밖>/pear_final
# 사과 2행, 11/20 16:35 run의 출발(곧게 놓은 출발), 100 m 전부
python -I -B tools/field_scenarios/field_sim.py run --world apple --field 16:35 --controller base
# 복도 02:33 run 그대로(그 run의 조율값, 'ground' 모형) / 같은 설정에서 틀어 놓은 출발
python -I -B tools/field_scenarios/field_sim.py run --world corridor --corridor-run 0233 --controller field
python -I -B tools/field_scenarios/field_sim.py run --world corridor --h0 20 --lat0 0.3 --controller final
# 모형 바꾸기, seed, 열 길이(0 = 입력 없음), SIM 시간
python -I -B tools/field_scenarios/field_sim.py run --world apple --h0 -20 --lat0 0.5 --row-len 44 --model Pf_slow --seed 1
# 격자의 한 출발을 열쇠로(list의 격자, 연구 run과 같은 열쇠)
python -I -B tools/field_scenarios/field_sim.py run --world apple --grid-start A_F1635_R44 --controller final
```

격자(이어서 돌릴 수 있다. 이미 `results.jsonl`에 있는 run은 건너뛴다):

```bash
python -I -B tools/field_scenarios/field_sim.py grid --world pear --model Pf --controller base final --seeds 0 1 2 \
  --out <저장소 밖>/pear_grid --workers 2 [--save-runs]
python -I -B tools/field_scenarios/field_sim.py grid --world corridor --controller base final --seeds 0 --out <저장소 밖>/corridor_grid
```

- 출력: 화면에 한 줄 요약(첫 진입, 엄격·느슨 정착, 달린 거리, 끝 이유, 실패 꼬리표)과 지표 JSON. `--out`이 있으면 `RUN.json`(조건, 모형 덮어쓰기 값, 지표, 끝 사건)과 `TICKS.npz`(`tk_*` 실행기 틱 추정값, `tr_*` 20 ms 참값)를 쓴다. 실행기 조율 파일은 `--out/tuning/`(없으면 임시 폴더)에 쓴다.
- 무작위 흐름의 열쇠는 `<묶음>_<조건 열쇠>`다(예: `orchard_P_h+10.0_l+0.50`, `corridor_0233`, `corridor_G_h+20_l+0.3`). 연구와 같은 열쇠라 같은 조건·seed면 연구 run과 같은 run이 된다(8절). `--field 16:35`의 열쇠는 `F1635`(연구의 조향 모형 맞춤 run)이고, 격자의 현장 같은 출발은 `A_F1635_R44`처럼 따로 있다(`--grid-start`).
- 한 run의 벽시계 시간(개발 PC 한 프로세스): 복도 약 20~35 s, 배 40 m 약 40 s, 사과 44 m 약 1분. SIM 시간은 입력한 열 길이에서 정한다(30 s + (열 길이 − 2 m) / 0.2 m/s, 사과 100 m면 520 s).
- 무거운 측정 규칙이 있는 팀 환경에서는 큰 격자를 돌리기 전에 잠금을 잡는다(`<작업 폴더>`의 규칙).

## 5. Gazebo 세계 만들기 (호스트, Docker 없음)

```bash
python -m pip install numpy scipy pillow matplotlib
python -I -B tools/field_scenarios/rasterise.py check                          # 명세 → 래스터가 발행본과 같은지
python -I -B tools/field_scenarios/make_gz_worlds.py --out <빌드 폴더>          # 세 세계 + 검사, 약 40 s
python -I -B tools/field_scenarios/make_gz_worlds.py --out <빌드 폴더> corridor --no-check   # 하나만, 검사 없이
python -I -B tools/field_scenarios/make_gz_worlds.py --out <빌드 폴더> apple --rough-preset w1   # rough를 W1 기본값으로
python -I -B tools/field_scenarios/gz_figures.py --worlds <빌드 폴더> --out <그림 폴더>
```

- `--out` 대신 `UBTS_FIELD_WORLDS_DIR`을 써도 된다. 저장소 안 폴더는 거절한다. 조각 SDF의 메시 경로는 `/field_worlds/<세계 id>/...`로 고정된다(컨테이너에 붙일 자리, `--mount`로 바꾼다).
- 결과: `<빌드 폴더>/<세계 id>/`에 `meshes/*.obj`(파일당 정점 6만 개 이하), `textures/*.jpg`, `<id>_<바닥>.models.sdf`(스택에 끼울 조각), `<id>_<바닥>.world.sdf`(차 없는 단독 세계, gz GUI 보기용), `<id>.cameras.sdf`(고정 카메라 top·start·side), `MANIFEST.json`(항목별 출처, 매개변수, 파일 SHA-256, 삼각형 수, 검사 결과).
- 검사(기본 켜짐): 띠 메시를 다시 래스터로 그려 반사 칸과 칸 단위로 대조, 띠에 다른 삼각형이 들어오지 않는지, 3,200 광선 수평 스캔을 3D 삼각형(cpu_lidar 규칙)과 빠른 SIM 래스터 LiDAR로 쏘아 대조, 1°·2° 기울인 스캔.

## 6. 정지 사진과 짧은 추격 영상 (Gazebo, 컨테이너 하나)

저장소의 관절 직접 조종 시연 틀(`steering.gz_direct_drive`, `gz_views`와 같은 길)로 찍는다. 안전 사슬이 없고 평가에 쓰지 않는다. 스택이 켜져 있으면 거절한다. Git Bash에서:

```bash
export MSYS_NO_PATHCONV=1 UBTS_FIELD_WORLDS_DIR=<빌드 폴더> UBTS_FIELD_RUNS_DIR=<출력 폴더>
export UBTS_STEER_IMAGE=ubts-steer-sim:wf17          # 기본값. 다른 이미지면 바꾼다
bash tools/field_scenarios/run_views.sh apple_row2 flat 0,0,0 apple_start
bash tools/field_scenarios/run_views.sh apple_row2 flat 0,0.35,20.6 apple_h20L
bash tools/field_scenarios/run_views.sh pear_row1 flat 30,0,0 pear_gap 0 150        # 차 카메라 먼 거리 150 m
bash tools/field_scenarios/run_views.sh corridor_1119 closed 0,0.118,19.0 corridor_0233
bash tools/field_scenarios/run_views.sh apple_row2 flat 10,0,0 apple_clip 12 150    # 12초 곧게 가는 추격 영상(개방 루프)
```

- 인자: 세계, 바닥, 차 자세 "s,d,각"(각 = 코 왼쪽 +), 이름, 영상 초, 차 카메라 먼 거리.
- 결과: `<출력 폴더>/views_<이름>_<n>/run/stills/parked_<시점>.png`(글자 띠)와 `_raw.png`, `VIEWS.json`, `views.log`, 영상이면 `run/field_views.mp4`(960×540). 시점은 `o_chase`, `o_driver`, `o_side`, `o_top`, `o_overview`, `rover`(차 카메라 640×360)다.
- 렌더링은 Docker Desktop(WSL2)의 GPU 경로가 기본이다(`compose.ubts-steer.yaml`과 같은 값). GPU가 없으면 `UBTS_RENDER_SOFTWARE=1`. 글자 띠에 한글 글꼴을 쓰려면 `UBTS_DEMO_FONT_FILE=<한글 TTF>`.
- 팀 환경 선택: `UBTS_HEAVY_LOCK=<잠금 폴더>`(있어야 시작), `UBTS_DOCKER_BUDGET=<docker_budget.py>`(4 GiB 예약과 해제).

## 7. 폐루프 틀어 놓은 출발 (Gazebo 스택)

사용자 스택(프로젝트 `ubts-steer`, 측정 치수 차)에 `compose.field_scenarios.yaml`을 더 얹는다. sim 서비스만 바뀐다. 장면 이름은 `w0_force`로 두고, 바닥과 기둥을 현장 세계 모델로 바꾼 장면을 `--reuse-scene`으로 넘긴다. 실행기, 브리지, ESP 흉내, 대시보드는 그대로다.

### 7.1 시작과 확인

```bash
export MSYS_NO_PATHCONV=1 UBTS_FIELD_WORLDS_DIR=<빌드 폴더> UBTS_FIELD_RUNS_DIR=<출력 폴더>
UBTS_STEER_IMAGE=ubts-steer-sim:wf17 UBTS_STEER_CLOCK=sim \
FIELD_WORLD=apple_row2 FIELD_GROUND=flat FIELD_SPAWN=0,0,0 FIELD_ROVER_CAMERA_FAR=150 \
  docker compose -p ubts-steer -f compose.ubts-steer.yaml -f compose.ubts-steer.measured.yaml \
    -f tools/field_scenarios/compose.field_scenarios.yaml --profile executor up -d
docker compose -p ubts-steer ps                                       # sim, dashboard healthy 뒤 120 s 더 기다린다
docker exec ubts-steer-sim-1 cat /runtime/cpu_lidar_status.json       # state running, scene.triangles 확인(사과 flat 354,257)
docker exec ubts-steer-executor-1 python3 -B -m steering.exec_run status
```

- 6 GiB가 필요하다(`compose.ubts-steer.yaml` 머리말). 정지 사진과 스택을 같이 켜지 않는다.
- `FIELD_WORLD`: `apple_row2` | `pear_row1` | `corridor_1119`. `FIELD_GROUND`: 1절의 바닥. `FIELD_SPAWN`: 처음 자세 "s,d,각". `FIELD_CAMERAS=0`이면 고정 카메라를 뺀다(RTF가 떨어질 때).
- 세계나 바닥을 바꿀 때는 내렸다가 다시 올린다(sim 서비스를 다시 만들면 같은 네트워크의 서비스가 ROS 그래프를 잃는다).

### 7.2 한 run

```bash
bash tools/field_scenarios/run_turned_start.sh apple_h20L 0 0.35 20.6 480 150 base
bash tools/field_scenarios/run_turned_start.sh apple_h20L 0 0.35 20.6 480 150 final
bash tools/field_scenarios/run_turned_start.sh pear_h17R 0 -0.19 -16.6 220 150 base     # 배 40 m는 약 2분
```

- 인자: 이름, s, d, 각(코 왼쪽 +), 기록 초, 차 카메라 초, 제어기(`base` | `final` | 제어기 JSON). 제어기는 `steering.exec_run start --controller`로 보낸다(`data/scenarios.json` `controllers.gazebo`: 2026-11-29 Gazebo run에 쓴 값).
- 차례: 장면 확인 → 달리는 run이 없는지 → `gz_splice.py pose`로 자세 놓기 → 20 s → 고정 카메라 top·start와 참값(`gz_cam_grab.py`), 차 카메라(`tools/steer_sim/capture_media.py camera`) 기록 → `exec_run start`(Start, Arm, 한 번 출발, 열 끝이나 정지에서 끝) → 기록 멈춤 → 실행기 기록 복사 → 참값 지표와 그림(`gz_truth_metrics.py`) → top 카메라 MP4(ffmpeg가 있으면, 4배속).
- 결과: `<출력 폴더>/<이름>_<n>/`에 `session.log`, `truth.csv`, `TRUTH_METRICS.json`(첫 진입, 엄격 정착), `truth_metrics.png`, `top/`, `start/`, `top_4x.mp4`, `media/cam/`, `exec_log/`.
- 끝내기(`-v`는 쓰지 않는다):

```bash
docker compose -p ubts-steer -f compose.ubts-steer.yaml -f compose.ubts-steer.measured.yaml \
  -f tools/field_scenarios/compose.field_scenarios.yaml --profile executor down -t 20
```

### 7.3 새 제어기 코드를 옛 이미지에서

이미지는 만들 때 `tools/row_executor`와 `sim/ubts`를 복사한다. 이 체크아웃의 확보 일정(`acquire_*`)이 없는 옛 이미지(예: `ubts-steer-sim:wf17`)에서 `final`을 돌리려면 `-f tools/field_scenarios/compose.exec_from_repo.yaml`을 마지막에 더한다. 실행기 컨테이너에 이 체크아웃의 `tools/row_executor`와 `sim/ubts/closed_loop/steer_control.py`를 읽기 전용으로 붙이고 실행기의 원본 대조를 끈다(SIM 전용, 차에는 쓰지 않는다). 이 체크아웃으로 이미지를 다시 만들면 필요 없다.

## 8. 확인한 것 (2026-12-01, 저장소로 옮기며, Docker·Gazebo 없이)

| 항목 | 결과 |
|---|---|
| `rasterise.py check` | 사과·배 래스터를 명세에서 다시 그려 발행본과 SHA-256이 같다 |
| `make_gz_worlds.py`(세 세계, 검사 켬, 약 40 s) | 메시 367개와 무늬가 연구 생성본과 바이트까지 같다. 삼각형(flat) 사과 354,257, 배 96,130, 복도 13,079. 띠 칸 되짚기 빠짐·넘침 0. 수평 스캔 대조: 사과 어긋남 0(스침 19 광선 제외), 배 0(스침 2), 복도 198 광선(0.41 %)이 관측 밖 칸 너머에서만 3D 반사 |
| `gz_splice.py splice`(호스트) | 측정 프로필 `w0_force` 장면에 9가지 세계·바닥을 끼웠다. 차 모델은 자세·카메라 먼 거리 말고 같고, 정적 삼각형은 조각과 같으며 읽기 문제 0 |
| `gz_field_views.py --build-only` | 배 1행 사진 장면을 만들었다 |
| `gz_truth_metrics.py` | 연구의 Gazebo run 참값으로 같은 정착·최대값을 냈다(첫 진입을 더함) |
| `field_sim.py` 연구 재현 | 과수원 4 run이 연구 v2 run과 첫 진입·엄격·느슨 정착·달린 거리까지 비트로 같다: 배 `P_h+10.0_l+0.50` Pf 시드 0 `base`(5.8608 / 9.3409 / 8.7186 / 37.837 m)와 `final`(3.7385 / 5.6880 / 4.9530 / 37.764 m), 사과 `A_h-20.0_l+0.50_R44` 시드 1 `base`(5.0032 / 12.0375 / 5.2552 / 41.816 m), 사과 `A_F1635_R44` 시드 0 `final`(0.1298 / 0.2644 / 0.1917 / 41.897 m). 복도 3 run이 연구 기록(소수 둘째 자리)과 같다: `0233` `final` 엄격 정착 3.97 m, `G_h+20_l+0.3` `final` 2.10 m, `G_h-15_l-0.6` `base` 정착 없음(달린 거리 20.88 m). 같은 네이티브 빌드(id a095e8ba5df82bb5)다 |
| compose | `docker compose ... config`(컨테이너를 띄우지 않음)로 덮어쓰기 두 파일이 저장소 맨 위 기준 경로로 풀리고, 빌드 폴더 변수가 없으면 거절하는 것을 보았다 |
| 시험 | `tests/test_field_scenarios.py` 14개 통과. 좌표 검사(`sim/ubts/field_world/coord_lint.py`, 엄격 규칙 포함) 0건 |

- 6·7절 명령은 이 판으로 아직 Docker·Gazebo에서 돌리지 않았다. 연구 때(2026-11-28~29) 같은 도구의 이전 판(경로와 환경 변수 이름만 다름)으로 정지 사진·추격 영상 여러 장면과 사과 2행 폐루프 한 쌍을 돌렸다.

## 9. 한계

- **Gazebo 폐루프는 끝까지 간 적이 없다.** 2026-11-29 사과 2행 한 쌍(기존·추천, +0.35 m·+20.6°)이 모두 약 11 m에서 브리지 `steering_feedback_stale`로 멈췄다. 원인은 찾지 못했다. 참값 첫 진입은 기존 4.95 m, 추천 3.96 m였고 엄격 정착은 없었다. 한 쌍이라 비교 근거로 쓰지 않는다.
- Gazebo 스택의 조향은 측정 치수 프로필(ABS-HOLD-8) 자리값이고 2절의 맞춘 모형이 아니다. Gazebo의 미끄러짐은 바퀴·바닥 마찰, 요철, 바퀴 힘에서만 생기고, 빠른 SIM의 옆 미끄럼 잡음·곡률 떠돎 항은 없다. 빠른 SIM은 운동학 차체라 마찰(`lowmu`)을 다루지 못한다.
- 세계: 줄은 곧고 바닥은 평평하다(가정). 휨, 기울기, 고랑, 풀 높이, 마찰은 재지 않았다. 배 줄기와 덕 기둥은 띠 안에서 5 cm 계단 모양이다. 카메라에는 띠 안의 반사 칸이 현장 반사율 그대로 성기게 보인다(띠를 촘촘하게 칠하면 LiDAR가 달라진다).
- 복도 래스터는 한 run의 스캔 정합이고 측량값이 아니다. 실행기의 LiDAR 속도가 복도에서 참값의 약 절반으로 읽혀 거리 멈춤이 생길 수 있다(연구 기록).
- 현장 값(출발 자세, 조율값, 끝 거리)은 실행기 추정값이다. 과수원에서 일부러 틀어 놓고 출발한 현장 기록은 없다.
- 명세 안의 상대 경로(`survey/…`, `orchard/out/…`)와 사진 이름은 연구 폴더 `<runs>/centre_study_1127/` 기준이다.
