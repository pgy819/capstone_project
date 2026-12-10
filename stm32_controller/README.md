# stm32_controller — NUCLEO-F401RE 펌웨어 (Stage 1 짐벌 + Stage 2 수평 유지)

STM32 한 장이 Stage 1(Pan/Tilt 추적 구동)과 Stage 2(3-RRS 수평 유지)를 함께 돌립니다. 그래서 두 Stage의 코드가 이 폴더 하나에 있고, **PlatformIO 빌드 환경(env)으로 무엇을 올릴지 고릅니다.**

| env | 올라가는 것 | 쓰는 때 |
|---|---|---|
| `rcws5` | Stage 1 추적 + Stage 2 수평 유지 (서보 ID 1~5, BNO085) | **5축 전체 운용** |
| `nucleo_f401re` | Stage 1 추적만 (서보 ID 1·2), HW-493 레이저 D2 | 상단부만 시험할 때 |
| `sysid` | 서보 시스템 식별 시험 모드 (계단·PRBS·처프 → PC 기록) | 게인 설계용 실측 |

```
pio run -e rcws5 -t upload
pio device monitor -e rcws5        # ST-LINK VCP 콘솔 115200: help
```

배선·핀은 [`../docs/PINMAP.md`](../docs/PINMAP.md) 한 곳에만 적습니다.

## 파일

| 파일 | Stage | 역할 |
|---|---|---|
| `src/main.c` | 공통 | 클록·주변장치 초기화, TIM2 500 Hz 제어 루프, 인터럽트 핸들러, env별 분기 |
| `src/link_proto.c` · `include/link_proto.h` | 1 | Pi ↔ STM32 패킷 v2 (16 B, CRC-16, 양방향). **Pi 빌드도 이 파일을 그대로 컴파일**합니다 |
| `src/protocol.c` | 1 | Pi 링크 수신 앞단 (USART6 DMA 링버퍼 → 패킷 v2 파서) |
| `src/servo_guard.c` | 1 | 조준 동작 다듬기·안전 감시 (데드밴드 히스테리시스, 속도 180 °/s·가속 1500 °/s² 제한, 발진 감시, 통신 끊김) |
| `src/feetech_sts.c` | 공통 | STS3215 버스 패킷 (SYNC WRITE, READ, ID·EEPROM 설정) |
| `include/laser.h` | 1 | HW-493 레이저 (추적 빌드 전용) |
| `src/servo_bus.c` | 2 | 틱마다 DMA 프레임 1개로 Stage 1·2 서보 5대를 함께 구동 |
| `src/stage2.c` | 2 | Stage 2 상태기계, VCP 콘솔 명령, 보정 저장, 진단 기록 |
| `src/stage2_kin.c` | 2 | 역기구학, IMU 장착 보정, 수평 유지 제어기 (HAL 없음) |
| `src/bno085.c` | 2 | BNO085 IMU (SH-2/SHTP over I2C, 자동 복구) |
| `src/sysid.c` | 시험 | 서보 시스템 식별 모드 |
| `tests/` | 시험 | PC에서 도는 C 시험: `test_guard.c`, `test_link.c`, `test_stage2.c` (명령은 각 파일 첫 줄) |
| `scripts/` | 빌드 | FPU 링크 옵션, PlatformIO 작업 `S2 autotune` / `S2 record 30 s` |

## 문서

- Stage 2 설정 순서·명령표·튜닝 기록: [`STAGE2.md`](STAGE2.md)
- 서보 식별 실측 절차: [`../docs/SYSID_FIELD.md`](../docs/SYSID_FIELD.md), MATLAB 분석: [`../matlab/README.md`](../matlab/README.md)
- Stage 2 튜닝 원본 기록: [`../docs/field_runs/stage2_tune/`](../docs/field_runs/stage2_tune/)
- Stage 1 실기 튜닝과 서보 내부 P 조정: [`../docs/STAGE1_TUNING.md`](../docs/STAGE1_TUNING.md)
- 팀원 시운전: [`../docs/TRIAL_RUN.md`](../docs/TRIAL_RUN.md)

## 최근 변경 (12월)
- 발진 감시(`Guard_OscStep`), 속도·가속 제한 강화, 데드밴드 히스테리시스.
- 패킷 v2 플래그 `RATE_FF`(표적 속도 피드포워드), `SELF_COMP`(도착 뒤 자기 움직임 제거).
- `nucleo_f401re` env: 틱마다 서보 실제 위치를 읽어 Pi로 보냄(POS 프레임 100 Hz). `rcws5`에서는 Stage 2가 읽기 슬롯을 쓰므로 꺼져 있음.
- Stage 2 다시 보정·자동 튜닝(Stage 1을 올린 상태): kp 0.100, ki 5.6, kd 0.004.
- 실기 확인 전(`s2-web` 브랜치): 하단부 상태 상향 프레임, 웹에서 수평 유지 켜기/끄기, IMU 끊김 자동 재개.

## 시험

```bash
cd tests
cc -std=c99 -O2 -Wall -Wextra -DRCWS_HOST_TEST -I../include test_guard.c  ../src/servo_guard.c ../src/feetech_sts.c -lm -o test_guard  && ./test_guard
cc -std=c99 -O2 -Wall -Wextra -DRCWS_HOST_TEST -I../include test_link.c   ../src/link_proto.c ../src/protocol.c -o test_link && ./test_link
cc -std=c99 -O2 -Wall -Wextra -DRCWS_HOST_TEST -I../include test_stage2.c ../src/stage2_kin.c ../src/feetech_sts.c ../src/bno085.c -lm -o test_stage2 && ./test_stage2
```
