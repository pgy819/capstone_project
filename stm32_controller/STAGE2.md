# Stage 2 펌웨어 (env `rcws5`) — 수평 유지 3축, STM32 단독

Stage 1 추적과 같은 TIM2 500 Hz 틱, 같은 서보 버스에서 Stage 2(ID 3·4·5 + BNO085)를 돌린다. Pi 없이 동작한다. ESTOP(B1 또는 소프트웨어)이 걸리면 서보 5개 모두 토크를 끈다.
배선은 `docs/PINMAP.md`를 따른다(I2C1 PB8/PB9, INT PB4, RST PB5, 3V3/GND, PS0·PS1 → GND). 주소는 0x4A/0x4B를 자동으로 찾는다(실기 보드는 0x4B).

```
pio run -e rcws5 -t upload        # 기존 nucleo_f401re / sysid 빌드는 바뀌지 않음
pio device monitor -e rcws5       # ST-LINK VCP 콘솔(115200, 입력 에코 on): help
```
VS Code에서는 PlatformIO 사이드바 `rcws5 → General → Upload / Monitor`를 쓴다.
- 모니터는 하나만 연다(COM3). 두 개를 열면 "액세스 거부"가 난다.
- 콘솔은 영문 입력(한/영 → A) 상태로 쓴다.

## 구조
| 파일 | 내용 |
|---|---|
| `src/stage2_kin.c` | IK(`s2_kin.pose` 이식, 뉴턴 + 해석 야코비안, 직전 해에서 시작), 장착 회전(중력만 사용) + yaw/trim 보정, 증분 PI + 자이로 D. HAL 없음 |
| `src/bno085.c` | SH-2/SHTP: INT(EXTI4) → I2C DMA 헤더 → 본문 → 파싱 → 이중 버퍼. Game RV + 보정 자이로 200 Hz. 자동 복구(무응답 100 ms / I2C 오류 연속 20회 / 인터럽트 폭주) |
| `src/servo_bus.c` | 틱당 DMA 프레임 1개로 Stage 1·2를 합침(SYNC WRITE 5대 43 B + 상태 READ 8 B). 토크 프레임이 위치보다 우선 |
| `src/stage2.c` | 상태기계, 서보 상태 감시, VCP 콘솔, 계단 시험 기록, 플래시 기록(섹터 7), 멈춤 기록(SRAM 0x20010000) |
| `main.c` | `RCWS_STAGE2`일 때만: Stage 1 버스 쓰기를 composer로, TIM2에서 `Stage2_Tick`, 메인 루프에서 `Stage2_Poll`, HardFault 기록 |
| `../tools/s2_autotune.py` | 자동 튜닝·기록(PlatformIO 작업 `S2 autotune` / `S2 step check` / `S2 record 30 s`. 사이드바에 안 보이면 Core CLI에서 `pio run -e rcws5 -t s2record`) |

상태: OFF → RECOVER(goal = 현재 위치, 토크 on) → RAMP_IN(30°/s로 중립) → NEUTRAL ⇄ RUN → RAMP_OUT → OFF, 그리고 ESTOP.
- **부팅하면 NEUTRAL까지만 간다.** RUN은 `s2 level on`으로 들어간다.
- `s2 stop`을 하면 수평 유지도 꺼진다.

## 처음 설정 순서
0. **IMU 확인 (서보 없어도 됨):** `s2 imu on`을 입력한다. 보드를 기울였을 때 roll/pitch가 따라 변하고, rate가 약 200 Hz, age가 10 ms 미만이며, i2c_err가 늘지 않으면 정상이다. `s2 imu off`로 끈다.
1. **부팅 메시지 확인:** `stage2: legs ok, imu 0x4B, …`가 나와야 한다. 크랭크가 ±52°보다 많이 벗어나 있으면 토크를 켜지 않는다. 이때는 혼 인덱스(2048 = 크랭크 수평)를 확인한다.
2. **ID와 중앙 (새 서보일 때만):** 서보를 하나만 연결하고 `s2 setid <old> <new>`를 입력한다. 크랭크를 수평으로 잡고 `s2 center 3|4|5`를 입력한다.
3. **방향:** `s2 dirtest 3|4|5`를 입력한다. 그 크랭크 끝이 위로 가면 +1이다. 세 다리를 확인한 뒤 `s2 dir a b c`를 입력한다.
4. **장착 보정:** 받침판을 수평 탁자에 두고 `s2 cal level`을 입력한 뒤 2초 동안 가만히 둔다. 그다음 **ID3 쪽**을 약 10° 들어 정지한 채 `s2 cal tilt`를 입력한다.
   - 기대 출력은 tilted ≈ (+각도, 0)이다.
   - 반대쪽을 들면 수평 유지가 반대로 움직인다(양의 되먹임).
   - 든 방향이 ID3 축에서 조금 벗어난 만큼은 5단계의 축 정렬이 측정해서 보정한다.
5. **자동 튜닝:** 모니터를 닫고 `rcws5 → Custom → S2 autotune`을 실행한다. 베이스는 움직이지 않게 두고, 손은 B1 가까이에 둔다. 약 4분 걸린다.
   - 0) 축 정렬: 롤/피치 계단 응답의 첫 움직임 방향을 재서 `s2 cal yaw`로 맞춘다.
   - A) Ki 스윕 → B) Kd 스윕 → C) Kp 스윕. 각 스윕은 오버슈트 25 % 초과 또는 진동 3회 이상이 나오는 첫 값에서 멈춘다.
   - D) 롤/피치 × ±3°로 검증한다. 통과하면 `s2 gains`와 `s2 save`까지 자동으로 한다.
   - 기록은 `docs/field_runs/stage2_tune/<날짜_시각>/`에 남는다(`summary.txt`, 계단별 CSV, `console.log`).
6. **수평 기준 미세 보정:** 플랫폼에 수평계를 올리고 `s2 level on`을 입력한 뒤, `s2 trim id 3|4|5 <deg>`로 맞춘다. 양수는 그 다리 쪽을 올리고, 음수는 내린다. 끝나면 `s2 level off` → `s2 save`.
   - 기준이 어긋나는 이유: `cal level`은 크랭크를 중립에 둔 자세를 수평으로 잡기 때문에, 기구 오차나 책상 기울기만큼 어긋난다.

## 콘솔 명령
| 명령 | 내용 |
|---|---|
| `s2 stat` | 상태, 기울기, 지령, 게인, IMU·버스 통계, ISR 시간, 다리별 위치·부하·전압·온도 |
| `s2 level on\|off` | 수평 유지(RUN) / 중립 유지 |
| `s2 start` / `s2 stop` | 토크 on(현재 위치 → 중립) / 중립으로 간 뒤 토크 off, 수평 유지 off |
| `s2 gains kp ki kd` | 게인. RUN 중에도 바로 적용 |
| `s2 cal level` / `s2 cal tilt` | 장착 보정 2단계 |
| `s2 cal yaw <deg>` | 플랫폼 x/y 축을 z축 기준으로 회전(autotune이 측정) |
| `s2 trim id 3\|4\|5 <deg>` / `s2 trim <roll> <pitch>` | 수평 기준을 옮김 |
| `s2 step r\|p <deg> [ms]` | RUN 중 기준 기울기 계단(0 → deg → 0), 250 Hz CSV 출력. 추종 오차 12° 초과 시 중단 |
| `s2 save` | 장착(yaw·trim 포함)·방향·게인을 플래시에 저장. NEUTRAL에서만 가능 |
| `s2 log on\|fast\|off` | 20 Hz(fast = 100 Hz) CSV(ms, roll, pitch, u_r, u_p, 스텝 3개, IMU age, flags). 입력이 안 보여도 `s2 log off`를 치고 Enter를 누르면 꺼짐 |
| `s2 imu [on\|off\|init]`, `s2 i2c 100\|400`, `s2 scan`, `s2 setid`, `s2 center`, `s2 dirtest`, `s2 dir`, `s2 vmin`, `s2 cal tol` | 진단·설정 |

## 안전 동작
- IMU 새 값이 25 ms 동안 없으면 지령을 유지하고, 500 ms 동안 없으면 RAMP_OUT → OFF로 간다(`s2 start`로 복구).
- 상태 READ(다리마다 150 ms)로 아래 조건을 감시하고, 하나라도 걸리면 RAMP_OUT으로 간다. 걸린 다리와 그때 읽은 값을 출력한다.
  - 오류 비트
  - 전압이 부팅 시 전압의 80 % 미만(하한 5.0 V, 7.5 V 어댑터 기준 6.0 V)
  - 온도 65 °C 이상
  - 부하 80 % 초과 3회 연속
  - 읽기 실패 10회
- 지령 제한
  - 플랫폼 ±20° 원판 안으로 투영해 포화시킨다(와인드업 방지).
  - 변화율은 120°/s로 제한한다.
  - 스텝은 2048 ± 592 안으로 제한한다.
- 리밋 사이클 감시 (아래 "실기 결과"의 해석 참고). 콘솔에 `[s2] limit cycle … controller reset`이 출력된다.
- B1을 누르면 ESTOP이 걸려 RESET 전까지 유지된다(실기 확인: 세 다리 부하 0.0 %).
  - 토크를 꺼도 기어 마찰 때문에 플랫폼은 거의 처지지 않는다.
  - RESET할 때 B1을 누르고 있으면 서보 ID 설정 모드로 들어간다.
- 메인 루프가 5초 동안 멈추면 TIM2가 멈춘 위치, 활성·대기 인터럽트, ISR 최대 시간을 SRAM에 기록한다. 다음 부팅 때 `PREVIOUS RUN: …`으로 출력된다.

## 실기 결과 (2026-11-30, v0.8e 조립체)
| 항목 | 값 |
|---|---|
| 서보 | ID 3·4·5, 중앙 2048, 방향 1 1 1, 공급 7.5 V |
| IMU | 0x4B, 200 Hz, I2C 400 kHz, 오류 0 |
| TIM2 ISR | 최대 39 µs, 평균 22 µs(2 ms 주기) |
| 축 정렬 | 보정 전 계단 응답 방향 오차 약 −27°(28회 모두, 게인과 무관) → `cal yaw` 합계 −29°, 잔여 ±5° 이내 |
| 게인 | **kp 0.100, ki 5.6, kd 0.0040** (±6° 계단 스윕, Ki 8에서 오버슈트 40 %). 처음 ±3° 튜닝 값(ki 8.0)은 큰 외란 뒤 리밋 사이클 |
| 계단 ±3°·±7° (롤·피치) | 오버슈트 5 % 이하, 정착 0.4~0.7 s |
| 세게 흔들기 (`S2 record 30 s`) | 리밋 사이클 감시가 1회 동작 → 재시작 0.5 s 뒤 0.1° 이내, 이후 30 s까지 0.05~0.1° |
| 기록 | `stage2_tune/20261130_040348`(축 오차 발견), `…_041128`(정렬), `…_042043`(±3° 튜닝), `…_051741`(리밋 사이클 기록), `…_052453`(±6° 재튜닝), `…_053107`(흔들기 확인) |

해석:
- **축 오차:** 축이 약 30° 어긋나면 적분 루프의 보정이 옆으로 비껴 들어간다. 레퍼런스 게인(Ki 32)에서는 이 때문에 원 운동이 생겼다.
- **응답 크기:** 계단 직후 플랫폼은 명령한 기울기의 약 63 %만 움직이고, 나머지는 적분 항이 채운다. 원인 후보는 링크 유격, IK 치수와 실제 기구의 차이, 서보 하중 처짐이다. 이것을 줄이면 게인을 더 올릴 수 있다.
- **리밋 사이클:** 유격 때문에 작은 진폭에서는 루프 이득이 낮게 보인다. 그래서 ±3°로 고른 게인은 큰 진폭에서 실효 이득이 약 1.6배가 된다. 세게 흔든 뒤에는 ±20° 포화와 120°/s 변화율 제한의 위상 지연이 더해져, 약 1 Hz 왕복이 스스로 유지됐다.
  - 대책 ① autotune 스윕을 ±6°로 하고, 검증을 ±3°와 ±7° 모두에서 한다.
  - 대책 ② 리밋 사이클 감시: 포화 상태에서 지령 방향이 120° 넘게 3번 뒤집히면(3 s 안) 제어기를 리셋하고 중립으로 갔다가 RUN을 다시 시작한다. 횟수는 `s2 stat`에 나온다.

## 남은 일
- Stage 1 펌웨어를 올린 뒤 할 일
  - Pan→Tilt를 SCS 포트 B에 데이지 체인으로 연결하고, 서보 5개 동시 버스 시험을 한다(`busy_skip`, 읽기 실패, ISR 시간).
  - 딸려 움직이는 yaw(`s2 stat`의 `yaw_par`, 최대 약 2°)를 Pan 지령에 더한다.
  - Stage 1의 travel window 밖에서 걸리는 소프트웨어 ESTOP이 Stage 2도 멈춘다. Pi 없이 운용할 때 이 동작을 어떻게 할지 정한다.
- 메인 루프 멈춤: 조립 직후 몇 차례 있었으나 원인 미확정. 멈춤 기록을 강화한 뒤로는 재현되지 않았다.
- 콘솔 수신에서 바이트가 깨진 적이 한 번 있다(`? 'help'`). autotune은 재전송으로 대응한다.
- 높이(heave) 제어: 범위가 ±3 mm이고 IMU만으로는 높이를 잴 수 없어서 하지 않기로 했다(2026-11-30).

## 시험
- 호스트: `cd host_test && cc -std=c99 -O2 -Wall -Wextra -DRCWS_HOST_TEST -I../include test_stage2.c ../src/stage2_kin.c ../src/feetech_sts.c ../src/bno085.c -lm -o test_stage2 && ./test_stage2`
  - IK: `s2_golden.h`(183자세) 대비 최대 0.00002°
  - 장착 보정: 무작위 50회 복원
  - 폐루프: 8°/−5° 계단 → 잔여 0.14°(데드밴드)
  - 버스 빌더, BNO 파서(연속 비트 포함)
- autotune 오프라인: `python ../tools/s2_autotune.py --sim [--sim-rotate -27]` (서보 지연 + IMU 지연 + 펌웨어 제어기 모델)
