# 현장 LiDAR·IMU 정합 재현

11월 과수원 지도 연구에서 사용한 롤링 서브맵 정합과 IMU 방향 고정을 복원한 녹화에 적용합니다. 실시간 대시보드 설치판과 별도의 오프라인 재현 도구입니다. 창에 포함된 IMU 샘플을 보간하며, 기존 연구의 각도·시간·차체 오프셋을 사용합니다.

```bash
python -m pip install numpy scipy
python tools/recorded_mapping/replay.py <복원한_녹화_폴더> <새_출력.npz>
```

입력은 `metadata.json`과 `mapping_source/sensors.jsonl.gz`입니다. [주행 기록 보관소](https://github.com/2026-BTS-UNI-Car/data_backup)의 기록별 복원 목록에서 두 파일을 확인하세요. GNSS와 카메라 행은 읽어들이기 전에 주제 이름으로 건너뜁니다.

출력의 `pose`는 초기 스캔 기준 LiDAR의 x·y(m), yaw(rad)입니다. `stamp`는 스캔 시각, `ok`는 초기화 또는 정합 성공 여부, `anchor`는 IMU 방향 고정 여부입니다. `kind`는 정합(0), 예측 유지(1), 초기화(2), 짧은 스캔(3)을 구분합니다. 기본은 기록된 빔 전체이며, `--beam-stride 8`로 더 가벼운 진단을 할 수 있습니다. 다른 빔 간격이나 다른 차량의 결과는 다시 평가해야 합니다.
