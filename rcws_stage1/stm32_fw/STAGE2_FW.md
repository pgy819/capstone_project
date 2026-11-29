# Stage 2 펌웨어 (env `rcws5`) — 수평 유지 3축, STM32 단독

Stage 1 추적과 같은 TIM2 500 Hz 틱·같은 서보 버스에서 Stage 2(ID 3·4·5 + BNO085)를 돌린다. Pi와 무관하게 동작하며, ESTOP(B1·소프트웨어)이면 서보 5개 모두 토크 off.
배선은 `docs/PINMAP.md`(I2C1 PB8/PB9, INT PB4, RST PB5, 3V3/GND, PS0·PS1·AD0 → GND).

```
pio run -e rcws5 -t upload        # 기존 nucleo_f401re / sysid 빌드는 바뀌지 않음
pio device monitor -b 115200      # ST-LINK VCP 콘솔: help
```

## 구조
| 파일 | 내용 |
|---|---|
| `src/stage2_kin.c` | IK(`s2_kin.pose` 이식, 뉴턴 + 해석 야코비안, 직전 해 시작), 장착 회전, 증분 PI + 자이로 D. HAL 없음 |
| `src/bno085.c` | SH-2/SHTP: INT(EXTI4) → I2C DMA 헤더 → 본문 → 파싱 → 이중 버퍼. Game RV + 보정 자이로 200 Hz |
| `src/servo_bus.c` | 틱당 DMA 프레임 1개로 Stage 1·2 합침 (SYNC WRITE 5대 43 B + 상태 READ 8 B) |
| `src/stage2.c` | 상태기계, 서보 상태 감시, VCP 콘솔, 플래시 보정 기록(섹터 7) |
| `main.c` | `RCWS_STAGE2`일 때만: Stage 1 버스 쓰기를 composer로, TIM2에 `Stage2_Tick`, 루프에 `Stage2_Poll` |

상태: OFF → RECOVER(goal = 현재 위치 후 토크 on) → RAMP_IN(30°/s로 중립) → NEUTRAL ⇄ RUN → RAMP_OUT → OFF, ESTOP.

## 첫 실행 순서 (콘솔)
0. **IMU만 먼저 확인 (서보 없어도 됨):** `s2 imu on` → 보드를 기울이면 chip roll/pitch가 따라 변하고, rate ≈ 200 Hz, age < 10 ms, i2c_err가 늘지 않으면 정상. `s2 imu off`.
1. 부팅 메시지 `stage2: legs ok, imu 0x4A, mount NOT CAL, dir NOT CAL` 확인. 크랭크가 ±52°보다 크게 벗어나 있으면 토크를 켜지 않는다 → 혼 인덱스(2048 = 크랭크 수평) 확인.
2. **방향:** `s2 dirtest 3` → ID3 크랭크 끝이 위로 가면 +1. 4, 5도 같은 방법 → `s2 dir 1 1 1`.
3. **장착:** 받침판을 수평 탁자에 두고 `s2 cal level`(2초 정지) → 손잡이 두 개를 잡고 ID3 쪽을 약 10° 들어 정지한 채 `s2 cal tilt`. 출력이 level ≈ (0, 0), tilted ≈ (+각도, 0)이면 정상. 움직임 기준은 기본 15 deg/s(손으로 들고 해도 됨), 엄격하게는 `s2 cal tol 5`.
4. `s2 save`(서보가 약 2초 멈춤) → 다음 부팅부터 자동으로 RUN.
5. `s2 level on` → `s2 stat`, `s2 log on`(20 Hz CSV)으로 확인.

## 안전 동작
- IMU 새 값 없음 25 ms → 지령 유지, 500 ms → RAMP_OUT → OFF (`s2 start`로 복구)
- 상태 READ(다리마다 150 ms): 오류 비트, 전압 < 9.0 V, 온도 ≥ 65 °C, 부하 > 80 % 3회 연속, 읽기 실패 10회 → RAMP_OUT
- 지령은 플랫폼 ±20° 원판에서 포화(원판 투영 = 와인드업 방지), 120°/s 변화율 제한, 스텝 2048 ± 592
- 소프트웨어 ESTOP 해제 → 현재 위치를 읽고 RECOVER (B1은 RESET까지 유지)

## 시험
- 호스트: `cd host_test && cc -std=c99 -O2 -Wall -Wextra -DRCWS_HOST_TEST -I../include test_stage2.c ../src/stage2_kin.c ../src/feetech_sts.c ../src/bno085.c -lm -o test_stage2 && ./test_stage2`
  - IK: s2_kin 기준값(`s2_golden.h`, 183자세) 대비 최대 0.00002°, 직전 해 시작 시 뉴턴 1회
  - 장착 보정 50회 무작위(뒤집힌 장착 + 오차) 복원, 폐루프 8°/−5° 계단 → 잔여 0.14°(데드밴드)
  - 버스 빌더: 2대 결과가 Stage 1 빌더와 바이트 동일, 에코·노이즈·체크섬 처리
- Cortex-M4 에뮬레이터(newlib float)에서도 같은 결과. 틱당 Stage 2 연산 약 5,600 명령 ≈ 85~135 µs 추정 → 실기 `s2 stat`의 `isr us`로 확인

## [VERIFY] 실기 확인
- 게인(KP 0.76, KI 32, KD 0.008)은 레퍼런스 기구 값 → `s2 gains`로 튜닝 후 `s2 save`
- 서보 전압 하한 9.0 V(`S2_VOLT_MIN_DV`), BNO 보드 풀업·PS0/PS1·AD0, I2C 400 kHz 클럭 스트레칭(`i2c_err`, `restarts`)
- 상태 READ 응답 수신(`bus reads / ok / fail`): FE-URT-1 에코 포함 수신 버퍼 방식
- Pan yaw 보정(딸려 움직임 yaw, `s2 stat`의 `yaw_par`)은 아직 Pan 지령에 더하지 않음
