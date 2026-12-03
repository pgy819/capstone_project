# PINMAP — 전체 배선·핀 단일 소스 (Stage 1 + Stage 2)

- 기준: `rcws_stage1/stm32_fw/src/main.c`, `feetech_sts.h`, `tools/pi/deploy.sh`, 팀 코드 `hyunjinscode`, Stage 2 레퍼런스 스크립트(2026-11-29)
- **2026-12-03부터 팀원 배선과 분리한 "우리 배선 v1"(§0)이 기준이다.** 팀원 배선과 다른 점은 레이저 D2 → D7, D2 = 서보 응답선, 서보 보드 power를 AVDD 대신 3V3 세 가지다. 서보 보드는 **FE-URT-2**(USB Type-C, CH343, URT-1과 헤더 동일).
- 새 핀을 쓰기 전에 이 표에 먼저 적는다. 코드 상수: STM32 `stm32_fw/include/stage2_pins.h`
- **Stage 2는 STM32 단독(env `rcws5`, `stm32_fw/STAGE2_FW.md`)으로 돌린다. RPi 벤치는 쓰지 않는다** → §1·§3은 팀원 레퍼런스 스크립트 검토 기록, §2의 Stage 2 RPi 핀은 예비

## 0. 우리 배선 v1 (Stage 1 + Stage 2 공통, 한 배선으로 모든 빌드)

원칙: Stage 2에서 실기 검증한 핀은 그대로 둔다(Stage 2 코드 무변경). 하나의 배선으로 `nucleo_f401re`·`rcws5`·`sysid` 빌드가 모두 돈다. 빌드마다 선을 바꿔 꽂지 않는다.

### 0.1 STM32 NUCLEO-F401RE

| 핀 | 위치 | 연결 | 신호 | 선 색 |
|---|---|---|---|---|
| PA9 | **D8** = CN10 21 | URT-2 **TXD** (같은 이름끼리) | USART1 TX, 1 Mbps | 파랑 |
| PA10 | **D2** = CN10 33 | URT-2 **RXD** | USART1 RX — **반드시 연결** (Stage 2 상태 읽기, 서보 자가진단) | 초록 |
| 3V3 | **CN6 4** | URT-2 **power** (헤더 쪽 3.3 V 기준 전원 — 없으면 응답이 STM32로 안 옴) | 전원 | 빨강 |
| PA8 | **D7** = CN10 23 | **HW-493 레이저 S** | GPIO 출력, High = 켜짐 (`laser.h`) | 흰색 |
| PC6 | CN10 4 | Pi 물리 핀 10 (GPIO15 RXD) | USART6 TX, 115200 | 노랑 |
| PC7 | **D9** = CN10 19 | Pi 물리 핀 8 (GPIO14 TXD) | USART6 RX | 주황 |
| PB8 | D15 | BNO085 SCL | I2C1 |
| PB9 | D14 | BNO085 SDA | I2C1 |
| PB4 | D5 | BNO085 INT | EXTI4, 하강 에지 |
| PB5 | D4 | BNO085 RST | 출력, Low = 리셋 |
| 3V3 | **CN7 16** | BNO085 VIN | **5 V 금지** | 빨강 |
| GND | CN6 / CN5 / Morpho 아무 GND | Pi GND, URT-1 GND, BNO085 GND, 레이저 `-` | 모두 공통 |
| (없음) | D0 / D1 | **쓰지 않음** | PA3/PA2 = USART2 = ST-LINK 콘솔. 헤더에는 기본적으로 연결 안 됨(SB62/63 열림) |
| (없음) | AVDD | **쓰지 않음** | 아날로그 기준 전원. 3.3 V는 CN6 4 / CN7 16의 3V3 |
| PC13 | — (B1 버튼) | 보드 내장 | 비상정지 / 부팅 시 누르면 서보 ID 1 → 2 |

### 0.2 Raspberry Pi 5

| 물리 핀 | 연결 |
|---|---|
| 8 (GPIO14 TXD) | STM32 PC7 (D9) |
| 10 (GPIO15 RXD) | STM32 PC6 |
| 6 (GND) | STM32 GND |
| CAM/DISP 0 또는 1 | Camera Module 3 Wide (22핀 FPC) |
| PCIe FPC + 40핀 | AI HAT+ (Hailo-8). 물리 핀 27·28 사용 금지 |

### 0.3 FE-URT-1과 서보

| 항목 | 연결 |
|---|---|
| UART 헤더 | TXD ← D8, RXD → D2, power ← 3V3, GND, DTR 미사용 (실기 확인 2026-12-03) |
| 신호 레벨 스위치 | 3V3 |
| SCS(TTL) 포트 A | ID3 → ID4 → ID5 (하단부 다리 90°·210°·330°) |
| SCS(TTL) 포트 B | ID2 Pan → ID1 Tilt |
| 전원 단자 | SH-7550A 7.5 V / 5 A (STS3215 7.4 V급) |
| USB | 서보 ID 설정 때만 노트북(`rcws_stage1/tools/sts_tool.py`). 이때는 STM32 D8선과 power(3V3)선을 뺌 |

### 0.4 팀원 배선과 다른 점

| 항목 | 팀원 배선 | 우리 배선 v1 | 이유 |
|---|---|---|---|
| 레이저 | D2 (PA10) | **D7 (PA8)** | D2는 서보 응답선. 레이저가 차지하면 Stage 2와 서보 자가진단이 안 됨 |
| D2 | 레이저 | **URT-1 응답선** | 같은 이유 |
| URT power | AVDD | **3V3 (CN6 4)** | 같은 3.3 V. 외부 전원은 3V3 핀이 정석 |

## 1. 팀원 레퍼런스 스크립트가 쓰는 배선 (검토 기록, 벤치는 미사용)

| 연결 | 레퍼런스 값 | 판정 |
|---|---|---|
| BNO08x I2C | RPi `board.SCL/SDA` = I2C1, GPIO3(핀5)/GPIO2(핀3), 주소 0x4A → 실패 시 0x4B | 겹침 없음 |
| BNO08x INT·RST | 안 씀 (폴링) | 쓸 경우 §2의 GPIO27/17 |
| 서보 버스 | RPi USB → FE-URT-1, `/dev/ttyACM0` 고정, 1 Mbps | **충돌 2건** (§3) |
| 서보 ID | 3, 4, 5 (`scan_ids`는 0~15 Ping) | Stage 1 ID 1·2와 겹치지 않음 |

## 2. Raspberry Pi 5 40핀 헤더

| 물리 핀 | GPIO | 용도 | 소유 |
|---|---|---|---|
| 1 | 3V3 | (예비) | — |
| 3 | GPIO2 | I2C1 SDA → BNO085 SDA | 예비 (벤치 미사용) |
| 5 | GPIO3 | I2C1 SCL → BNO085 SCL | 예비 (벤치 미사용) |
| 6 / 9 | GND | STM32 GND, BNO085 GND | 공용 |
| 8 | GPIO14 | UART0 TXD → STM32 PC7 (`/dev/ttyAMA0`, 115200) | **Stage 1 — 사용 금지** |
| 10 | GPIO15 | UART0 RXD ← STM32 PC6 | **Stage 1 — 사용 금지** |
| 11 | GPIO17 | BNO085 RST (Low 활성, 선택) | 예비 (벤치 미사용) |
| 13 | GPIO27 | BNO085 INT (H_INTN, Low 활성, 선택) | 예비 (벤치 미사용) |
| 27 / 28 | GPIO0/1 | HAT ID EEPROM (AI HAT+) | **예약 — 사용 금지** |
| — | CSI / PCIe FFC | Camera Module 3 Wide / Hailo-8 | Stage 1 |

- I2C 켜기: `/boot/firmware/config.txt`에 `dtparam=i2c_arm=on`. 클럭 스트레칭 문제 시 `dtparam=i2c_arm_baudrate=100000`부터 [VERIFY].
- BNO085 보드 핀: **PS0·PS1 → GND (I2C 모드)**, **AD0 → GND (0x4A)**. 떠 있으면 SPI/UART 모드나 주소가 바뀜 [VERIFY: 보드 풀다운 유무].

## 3. 레퍼런스 스크립트의 충돌 2건 (RPi 벤치를 쓸 경우에만 해당)

| # | 충돌 | 원인 | 처리 |
|---|---|---|---|
| C1 | `/dev/ttyACM0` 고정 | Nucleo ST-LINK VCP도 Pi USB에 꽂히면 `/dev/ttyACMx`로 잡힘 → 서보 패킷이 STM32 VCP로 가거나 순서가 바뀜 | `/dev/serial/by-id/`로 찾고 ST 벤더(0x0483)는 제외 (`s2_hw.find_urt1_port`) |
| C2 | 한 버스에 마스터 둘 | STM32 USART1(PA9/PA10)이 같은 FE-URT-1 TTL 단자에 물려 있으면 500 Hz SYNC WRITE(ID 1·2)와 RPi 패킷이 섞임 | 벤치(A단계)에서는 **STM32 TX/RX 선을 URT-1에서 뺌**. 시작 전 버스 무신호 검사(`s2_hw.bus_is_quiet`), 실패 시 중단 |

## 4. STM32 NUCLEO-F401RE

| 핀 / 자원 | Arduino | 용도 | 소유 |
|---|---|---|---|
| PA9 | D8 | USART1 TX 서보 버스 1 Mbps, TX DMA2_Stream7 Ch4 | Stage 1 (Stage 2 ID 3·4·5도 여기 공유, B단계) |
| PA10 | D2 | USART1 RX 서보 버스 (응답 수신) | Stage 1 + Stage 2 |
| **PA8** | **D7** | **HW-493 레이저 S (푸시풀 출력, High=ON), 모든 빌드** | Stage 1 (`laser.h`) |
| PC6 / PC7 | — (Morpho) | USART6 Pi 링크 115200, DMA2_Stream1/6 Ch5 | Stage 1 |
| PA2 / PA3 | D1 / D0 | USART2 ST-LINK VCP | Stage 1 |
| PA4 | A2 | 버스 방향(자동 방향 어댑터라 무해) | Stage 1 |
| PA5 | D13 | LD2 | Stage 1 |
| PC13 | — | B1 ESTOP / ID 설정 (EXTI15_10 대역) | Stage 1 |
| TIM2 / TIM5 | — | 500 Hz 루프 / sysid 1 µs 타임스탬프 | Stage 1 |
| **PB8** | D15 | **I2C1 SCL (AF4) → BNO085 SCL** | Stage 2 (B단계) |
| **PB9** | D14 | **I2C1 SDA (AF4) → BNO085 SDA** | Stage 2 (B단계) |
| **PB4** | D5 | **BNO085 INT → EXTI4 (전용 벡터, 하강 에지)** | Stage 2 (B단계) |
| **PB5** | D4 | **BNO085 RST (푸시풀 출력, Low 활성)** | Stage 2 (B단계) |
| DMA1_Stream0 Ch1 | — | I2C1 RX (TX는 초기화 때만, 블로킹) | Stage 2 — DMA1_Stream6 비어 있음 |
| USART2 RX (IT) | — | VCP 콘솔 명령 (`help`), NVIC 5 | Stage 2 |
| Flash sector 7 | 0x08060000 | Stage 2 보정 기록 (장착·방향·게인) | Stage 2 |

- NVIC (group 4): 버스 1 → TIM2 2 → Pi 링크 3 → **IMU(EXTI4·I2C1·DMA1) 4** → USART2 콘솔 5 → SysTick 15. TIM2 ISR 안에서 I2C를 기다리지 않는다.
- 서보 버스: ID 1~5가 USART1 하나를 공유. 틱마다 DMA 프레임 1개(SYNC WRITE 5대 43 B + 상태 READ 8 B ≈ 0.51 ms / 2 ms).
- PB4는 리셋 직후 JTAG NJTRST(내부 풀업)이지만 SWD 디버깅에는 쓰이지 않음. GPIO 초기화로 일반 입력 전환.
- PB8/PB9는 Nucleo 쪽 외부 풀업 없음 → BNO 보드 풀업 사용 [VERIFY], 프로젝트 보유 1 kΩ는 I2C에 너무 강함(4.7 kΩ 권장, 없으면 보드 풀업만).

## 5. 전원·접지

- BNO085: 3.3 V = Nucleo 3V3. 5 V 금지.
- 서보 전원은 URT-1 전원 단자에 SH-7550A 7.5 V / 5 A (STS3215 7.4 V급. 이전 문서의 "12 V"는 오기). Pi·STM32·URT-1 GND 공통.
