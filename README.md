# 5축 시선 안정화 시스템

카메라로 표적을 찾아 따라가는 **상단 2축(Pan/Tilt) 짐벌**(Stage 1)과, 받침이 기울어도 짐벌을 수평으로 유지하는 **하단 3축 수평 유지 플랫폼**(Stage 2)을 합친 시스템이다.

방산 장비에 쓰이는 시선 안정화(LOS Stabilization) 구조는 성능이 뛰어나지만 매우 비싸다. 이 구조를 저가 부품과 3D 프린팅만으로 만들어, 방범 카메라나 스포츠 자동 촬영처럼 민간에서도 쓸 수 있게 하는 것이 출발점이었다. 하단 플랫폼을 따로 만든 이유는 받침이 흔들리는 환경(차량, 선박 등)에서도 추적 성능을 지키기 위해서다.

## 결과 요약

| 항목 | 결과 |
|---|---|
| 이동 표적 추적 지연 | K 2.8의 245 ms(Pan) → **약 92~102 ms** (피드포워드 50 % 기준, 약 2.4~2.7배 단축; 오차 적분 버그 수정 + 실측 기반 게인 + 피드포워드) |
| 멈춘 표적 지나침 | 0.3° 이하 (K 6) |
| 서보 응답 | 내부 P 조정으로 약 12~13 % 단축 (t50 124 → 108 ms) |
| 하단 수평 유지 | 받침을 10~19° 기울여도 플랫폼 기울기 0.6° 이내 (외란의 약 97~98 % 상쇄) |
| 1시간 연속 운전 | 플랫폼 기울기 RMS 0.058°, 이상 상태 0, 서보 온도 25~28 °C에서 열 평형 |

결정 과정과 근거는 [docs/DECISIONS.md](docs/DECISIONS.md), 실험 기록은 [docs/STAGE1_TUNING.md](docs/STAGE1_TUNING.md)(Stage 1)와 [docs/INTEGRATION_TESTS.md](docs/INTEGRATION_TESTS.md)(5축 통합)에 정리했다.

## 구성

| 구성 | 사양 | 역할 |
| :--- | :--- | :--- |
| 상위 제어기 | Raspberry Pi 5 + Hailo-8 (AI HAT+), Camera Module 3 Wide | 표적 검출(YOLOv8s), 추적, 조준 각도 계산, 웹 조작·전시 화면 |
| 하위 제어기 | STM32 NUCLEO-F401RE | 500 Hz 제어 루프: Stage 1 조준 구동 + Stage 2 수평 유지, 안전 감시 |
| 구동기 | Feetech STS3215 × 5 (1 Mbps 버스 하나) | Stage 1: Tilt ID 1, Pan ID 2 · Stage 2: 다리 ID 3·4·5 |
| 센서 | BNO085 IMU | 플랫폼 기울기 |
| 기구 | 3D 프린팅 (CadQuery 생성기) | 짐벌, 3-RRS 플랫폼, 통합 하우징 |

## 동작 원리 (한 줄씩)

- **Stage 1 조준(Best):** 촬영한 순간의 짐벌 각도와 화면 속 표적 각도를 더해 받침 기준의 표적 방향을 구하고, 알파-베타 필터로 명령이 도착할 시점까지 예측한다. 짐벌이 스스로 움직인 만큼은 STM32가 빼 주고, 표적 속도의 30 %를 미리 실어 준다(피드포워드).
- **거리별 가변 게인:** 표적이 화면에서 차지하는 각도로 거리를 대신해, 가까울수록 게인을 낮춘다(K 6 → 약 2.1).
- **Stage 2 수평 유지:** IMU로 플랫폼 기울기를 재고, 역기구학으로 세 다리 크랭크 각을 계산해 기울기를 0으로 되돌린다(증분 PI + 자이로 D).
- **안전:** 추적 성능보다 기구 보호가 먼저다. 속도·가속 제한, 회전 범위 제한, 스윙 감시, 통신 끊김 시 제동, 서보 온도·전압·부하 감시, 비상 정지 두 곳.

## 개발 방식

코드와 실험 도구(Auto-tune, 서보 계단 응답 도구, 자동 튜닝 스크립트 등)는 AI(Claude)를 이용해 만들었다. 무엇을 만들지, 어떤 방식으로 풀지는 직접 정했고, 실기 실험과 측정, 결과 판단도 직접 했다. 시뮬레이션 값이 실기에서 맞지 않으면 실측을 믿었고(K 8 → K 6), 측정 도구가 믿을 만한지부터 확인했다(Auto-tune 대신 서보 단독 측정 도구 제작). 기능은 "필요한가? 왜 필요한가?"에 답할 수 있는 것만 넣었다.

## 현재 상태 (2026-12-17)

| 부분 | 상태 |
|---|---|
| Stage 1 추적 | 튜닝 완료. Best 조준, K 6 / D 3 / FF 30 %, 거리별 가변 K, 서보 내부 P 64 |
| Stage 2 수평 유지 | 완료. 상단을 올린 상태로 재보정·자동 튜닝 통과 (kp 0.100, ki 5.6, kd 0.004) |
| 5축 통합 (env `los5`) | 검증 완료. 15분 통합 운전, 외란 실험, 1시간 연속 운전 통과 |
| 전시 화면 | `http://<pi>:8080/show`. 하단부 상태·수평계·다리 온도, 관리자 모드(고장 진단·복구 버튼) |
| 알려진 한계 | 받침을 세게 흔들면 IMU INT 선 접촉이 흔들린다 (자동 복구로 버티지만 배선 고정 필요). 구동 범위(±20°)를 넘는 기울기는 보상하지 못한다 |

시운전 방법: [docs/TRIAL_RUN.md](docs/TRIAL_RUN.md)

## 폴더

```text
capstone_project/
├── rpi_tracker/        Raspberry Pi 5 표적 검출·추적 런타임 (C++, CMake) + 웹 조작·전시 화면
├── stm32_controller/   STM32 펌웨어: Stage 1 구동 + Stage 2 수평 유지 (PlatformIO, env로 선택)
├── tools/              Python 도구: Pi 배포(pi/), 로그 분석, 서보 도구, Stage 2 자동 튜닝·기록
├── matlab/             서보 식별, 추적 루프 설계, 지연 vs 오차 시뮬레이션
├── mechanical/         기구 생성기(generators/)와 현재 출력 묶음(release/)
└── docs/
    ├── DECISIONS.md    주요 결정 기록 (문제 → 측정 → 결정 → 배운 점)
    ├── PINMAP.md       전체 배선·핀 (여기 한 곳에만 적음)
    ├── TRIAL_RUN.md    시운전 안내 (켜는 순서, 비상 정지, 관리자 모드)
    ├── STAGE1_TUNING.md  Stage 1 실기 튜닝 기록과 최종 설정
    ├── INTEGRATION_TESTS.md  5축 통합 시험 기록 (외란, 1시간 연속 운전, 현장 결함)
    ├── DEMO_SAFETY.md  4시간 시연 안전 계획
    ├── SYSID_FIELD.md  서보 식별 실측 절차
    ├── field_runs/     현장 실행·튜닝 기록 (Stage 1 run, Stage 2 튜닝·외란·연속 운전)
    └── archive/        지금 구조와 맞지 않는 옛 문서
```

각 폴더의 README에 빌드·실행 방법과 파일별 역할이 있다.

## 빠르게 시작하기

**STM32** (VS Code + PlatformIO, `stm32_controller` 폴더 열기)
```bash
pio run -e los5 -t upload        # 5축 전체. 상단부만: -e nucleo_f401re, 서보 식별: -e sysid
```

**Raspberry Pi** (Pi 터미널에서 한 줄. 받아서 빌드·시험하고 시작 페이지 서비스까지 설치)
```bash
curl -fsSL https://raw.githubusercontent.com/pgy819/capstone_project/main/tools/pi/deploy.sh | bash
```
- 시작/종료 페이지 `http://<pi>:8000/`, 조작 화면 `http://<pi>:8080/`, 전시 화면 `http://<pi>:8080/show`
- 인증이 없으므로 같은 LAN에서만 쓴다

**기구:** [mechanical/README.md](mechanical/README.md)의 "다시 만들기"

## 배선 (전체 표는 [docs/PINMAP.md](docs/PINMAP.md))

- **RPi 5 ↔ STM32** (USART6, 115,200 bps, 패킷 v2): Pi `GPIO14(TXD)` → STM32 `PC7`, Pi `GPIO15(RXD)` ← STM32 `PC6`, GND 공통
- **STM32 ↔ 서보 버스** (USART1, 1 Mbps): `PA9(D8)` TX, `PA10(D2)` RX → FE-URT-2 서보 드라이버 보드
- **BNO085** (I2C1, 0x4B): SCL `PB8(D15)`, SDA `PB9(D14)`, INT `PB4(D5)`, RST `PB5(D4)`, VIN 3V3
- **서보 회전 범위 (소프트웨어 제한):** Pan ±125°, Tilt ±45° (끝까지 돌려 케이블이 당기지 않는 것 확인)

## 버전과 태그

버전은 폴더 복사가 아니라 커밋과 태그로 남긴다. `git checkout <태그>`로 그 시점 전체를 볼 수 있다(돌아오기: `git checkout main`).

| 태그 | 날짜 | 내용 |
| :--- | :--- | :--- |
| `stage1-v1-python` | 10/12 | Python 비전 + 2D 칼만 + 8 B UART + STM32 PD (첫 구현) |
| `stage1-v2-cpp` | 10/27 | C++ 비전 런타임으로 교체 (Python 지터가 120 fps 예산 초과) |
| `stage1-v3-det-tuning` | 11/4 | YOLO 전처리 고속화, 검출기 A/B 도구 |
| `stage1-v4-scenarios` | 11/19 | 추적 시나리오, 다중 트랙, STM32 안전 감시 |
| `stage1-v4.1-link-web` | 11/22 | 패킷 v2 양방향 링크, 웹 조작 화면, 정면 보정 |
| `stage2-fw-v1.0` | 11/29 | Stage 2 수평 유지 펌웨어 완성 (자동 튜닝) |
| `archive-before-cleanup` | 12/2 | 저장소 정리 직전 (옛 기구 버전·폴더 구조 보존) |
| `mech-final-v1` | 12/6 | 최종 기구 (통합 v2.0e) |
| `stage1-tuned-1208` | 12/8 | Stage 1 실기 튜닝 완료 |
| `integrated-v1` | 12/10 | 5축 통합 동작 확인, 전시 화면 |
| `integrated-v2` | 12/16 | 현장 결함 수정(콘솔 수신, I2C 오류 처리), 통합 시험·1시간 연속 운전 통과 |

## 개발 제약

- 모델 학습(파인튜닝)과 HEF 재컴파일은 시간이 너무 오래 걸려 하지 않았다. 검출기는 Hailo Model Zoo의 COCO YOLOv8s로 고정했다.
- 추가 구매가 필요한 선택은 하지 않았다. 보유 부품과 3D 출력물로 해결했다.
