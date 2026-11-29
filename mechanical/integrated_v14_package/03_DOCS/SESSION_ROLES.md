# 세션 분담 (2026-11-20 결정, 11-28 갱신)

| 세션 | 담당 | 건드리지 않는 것 |
|---|---|---|
| **YOLO 튜닝 기법과 RCWS 반영 현황** | Stage 1 코딩: RPi C++ 런타임(비전·MOT·필터·게이트), Stage 1 STM32 펌웨어, 통신(U1~U7), 시험·로그 도구, MATLAB | 기구 CAD, Stage 2 코드 |
| **Stage 2 코딩 세션** (11-28 신설) | Stage 2 펌웨어(서보 ID 3·4·5, BNO085, 역기구학, 수평 유지 제어, 안전), Stage 2 보정·시험 도구. Stage 1 펌웨어는 Stage 2 연결에 필요한 최소 변경만 | 기구 CAD, Stage 1 비전 코드 |
| **기구부 설계 세션** | 기구 전부: CadQuery 생성기(`mechanical/`), STEP/STL, 뷰어 아티팩트, 조립·출력 검증, 치수 실측 반영 | RPi·STM32 코드 |

- Stage 2 코딩 세션 시작 프롬프트: `claude/STAGE2_CODING_PROMPT.md`

## 인계 규칙
- 공통 상태는 `claude/PROJECT_STATUS.md` 하나로 유지. 각 세션은 자기 담당 절만 갱신 (코딩: §3·§4.1~4.3·§4.6·§5·§6.1~6.2 / 기구: §4.4·§6.3). Stage 2 코딩 세션은 Stage 2 관련 항목만.
- 세션끼리 대화 내용은 공유되지 않음. 결정·변경은 반드시 이 문서들이나 저장소 커밋으로 남길 것.
- 경계에 걸친 항목은 아래 표에 적고, 상대 세션이 읽고 처리.

## 경계 항목 (기구 ↔ 코드)
| 항목 | 기구 쪽 값 | 코드 쪽 반영 위치 | 상태 |
|---|---|---|---|
| Pan 소프트 제한 | ±125° (EEPROM 626~3470) | `stm32_fw/src/main.c` PAN 제한, `servo_guard` | ✅ 일치 (8df9129) |
| Tilt 가동 범위 | 기구 확정 시 결정 | `main.c` Tilt 1536~2560 | 기구 확정 후 재확인 |
| 회전부 하중·관성 | 약 116 g, 0.024 N·m | sysid 하중 조건, 가속 제한 3000°/s² | 조립 후 sysid로 확인 |
| 카메라 장착 위치·광축 오프셋 | 기구안별 상이 | `composeLOS` 카메라 모델, `[measure]` 보정값 | 기구 확정 후 측정 |
| Nucleo B1(ESTOP) 접근성 | 통합 v1.4-I: Nucleo는 하우징 바닥 왼쪽 앞, 뚜껑을 덮으면 버튼이 가려짐 | `Estop_Task` (B1) | ⚠ 통합판은 외부 버튼 배선 필요 |
| **Stage 2 서보** | STS3215 ID 3·4·5 = 다리 90°·210°·330°, ID 1(Tilt)·2(Pan)와 같은 버스 | 서보 ID·SYNC WRITE 5대 (43 B, 1 Mbps에서 약 0.43 ms) | Stage 2 코딩 세션 |
| **Stage 2 중립·제한** | 크랭크 수평 = 2048, 크랭크 ±52° = 2048 ± 592 스텝 (플랫폼 ±20°). 기구학적 끝 약 26.5°, 30°에서 크랭크가 받침판에 닿음 | servo_guard 축 제한 추가 | Stage 2 코딩 세션 |
| **Stage 2 서보 회전 방향** | 세 서보 같은 방향 장착. 스텝 증가 ↔ 크랭크 끝 위/아래 미확인 | 부호 상수 1개 | [VERIFY] 조립 후 |
| **Stage 2 역기구학** | `mechanical/stage2/s2_kin.py` `pose(roll, pitch, dz)` → 크랭크 3개 (v0.1 이후 치수 불변). 딸려 움직임 ±20°에서 수평 2.1 mm, yaw 2.1° | STM32 이식 + 호스트 시험, yaw는 Pan 보정 | Stage 2 코딩 세션 |
| **Stage 2 IMU** | **BNO085 (TS2129Y-BNO085 / GY-BNO08X)**, I2C 0x4A(ADR High면 0x4B, 스캔으로 확인) + INT + RST, SH-2 프로토콜. 단독 v0.8: 플랫폼 아래 S08, 부품 면 아래, 긴 변 = 플랫폼 x. 통합 v1.4-I: 플랫폼 윗면 90° 다리 팔, 부품 면 위, 긴 변 = 접선(10° 방향), 헤더는 판의 창으로 아래. Game Rotation Vector(자력계 미사용) 권장 | 센서 축 변환은 보정 루틴으로. I2C·INT·RST 핀 미정 | Stage 2 코딩 세션 |
| **Stage 2 IMU 배선** | 6가닥(3.3V·GND·SDA·SCL·INT·RST). 통합판: 헤더가 플랫폼 창을 지나 아래로 → 뚜껑 가운데 구멍 → 하우징, 약 25~30 cm. STM32 I2C·INT·RST 핀 미정(I2C 후보 PB8/PB9) | I2C 초기화, INT(EXTI), 버스 멈춤 복구 | 핀 확정 후 이 표에 기록 |
| **Stage 2 전원** | 서보 5개 한 전원 12 V (별도 어댑터, 하우징 뒷면 구멍) | 전류·전압 감시·저전압 처리 | 용량 확인 필요 |

## 코드 기준점
- 로컬 `C:\capstone_project` 브랜치 `main` 하나 (preview-stack·stage2-mech는 main에 합침, 11-26).
- 기구 최신: Stage 2 v0.8 (`claude/STAGE2_MECH.md`), 통합 v1.4-I (`claude/INTEGRATED_V10.md`). 생성기 소스는 `C:\capstone_repo\mechanical\stage2_v08_src`, `...\integrated_v14_src`.
