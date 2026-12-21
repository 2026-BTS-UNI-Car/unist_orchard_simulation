# 현장 ESP32-S3 펌웨어 소스

`BTS7960_Serial_Control/`는 11월 현장 시험에 사용한 ABS-HOLD-8-REBOUND-LIMITS SMOOTH r5 빌드에 보관된 Arduino 스케치입니다. 줄 끝만 LF로 변환했습니다. `firmware/ubts_steer_v3/`는 별도의 시뮬레이션·규격 구현입니다.

빌드에 사용한 환경은 Arduino-ESP32 `2.0.17`, ESP32-S3, 부팅 시 USB CDC 활성화입니다.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc firmware/field_esp32_s3/BTS7960_Serial_Control
```

보관한 r5 앱 이미지 SHA-256은 `f448b2db81efcde4e54570bb06c79c1e6ba5a3ce29672a45793aedf244c5f9ac`입니다. 현장 브리지가 보고한 펌웨어 가족 이름은 확인했으며, 이번 보관 작업에서는 장비 플래시의 바이너리 재대조를 하지 않았습니다. 현장 영점과 양끝 보정은 설치 장치별 설정입니다.
