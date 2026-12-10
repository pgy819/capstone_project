# 5축 시선 안정화 시스템

카메라로 표적을 찾아 따라가는 **상단 2축(Pan/Tilt) 짐벌**(Stage 1)과, 받침이 기울어도 짐벌을 수평으로 유지하는 **하단 3축 평형 플랫폼**(Stage 2)을 합친 시스템입니다. 고가의 원격 무장 스테이션(RCWS) 구조를 저가 부품과 3D 프린팅으로 만드는 것이 출발점입니다.

| 구성 | 사양 | 역할 |
| :--- | :--- | :--- |
| 상위 제어기 | Raspberry Pi 5 + Hailo-8 (AI HAT+), Camera Module 3 Wide | 표적 검출(YOLOv8s), ZNCC 추적, IMM 상태 추정, 조준 각도 산출, 웹 조작 화면 |
| 하위 제어기 | STM32 NUCLEO-F401RE | TIM2 500 Hz 루프: Stage 1 조준 구동 + Stage 2 수평 유지, 안전 감시 |
| 구동기 | Feetech STS3215 × 5 (1 Mbps 버스 하나) | Stage 1: Tilt ID 1, Pan ID 2 · Stage 2: 다리 ID 3·4·5 |
| 센서 | BNO085 IMU (Stage 2) | 플랫폼 기울기 |
| 기구 | 3D 프린팅 (CadQuery 생성기) | 짐벌, 3-RRS 플랫폼, 통합 하우징 |

## 현재 상태 (2026-12-10)

| 부분 | 상태 |
|---|---|
| Stage 1 추적 (Pi 런타임 + STM32) | **튜닝 완료.** 조준 Best(절대 방위 알파-베타 + Smith 예측 + 피드포워드), K 6 / D 3 / FF 30 %, 거리별 가변 K, 서보 내부 P 64 |
| Stage 2 수평 유지 | **완료.** Stage 1을 올린 상태로 재보정·자동 튜닝 통과(kp 0.100, ki 5.6, kd 0.004) |
| 5축 통합 (env `rcws5`) | **동작 확인.** 남은 일: IMU 배선 정리(INT 선 접촉), 4시간 연속 운전 시험 |
| 전시 화면 | `http://<pi>:8080/show`, Pi 바탕화면 "RCWS 전시 화면" 아이콘 |
| 하단부 웹 표시 (12-10, **실기 확인 전**) | 전시 화면에 하단부 상태·수평계·다리 온도, 수평 유지 켜기/끄기 버튼, IMU 끊김 자동 복구. STM32에 `rcws5`를 다시 올려야 동작 |
| 관리자 모드 · 자동 복구 (12-10, **실기 확인 전**) | 전시 화면 맨 아래: 고장 진단 표 + 복구 버튼. 하단부 일시 고장 자동 재시작(10분 3회 한도), 추적 프로그램 종료 시 자동 재실행 |

**시운전:** [docs/TRIAL_RUN.md](docs/TRIAL_RUN.md)

## 폴더

```text
capstone_project/
├── rpi_tracker/        Raspberry Pi 5 표적 검출·추적 런타임 (C++, CMake) + 웹 조작 화면
├── stm32_controller/   STM32 펌웨어 하나에 Stage 1 구동 + Stage 2 수평 유지 (PlatformIO, env로 선택)
├── tools/              Python 도구: Pi 배포(pi/), 로그 분석, 서보 식별 캡처, Stage 2 자동 튜닝
├── matlab/             서보 식별, 추적 루프 설계, 지연 vs 오차 시뮬레이션
├── mechanical/         기구 생성기(generators/)와 현재 출력 묶음(release/)
└── docs/
    ├── PINMAP.md       전체 배선·핀 (여기 한 곳에만 적음)
    ├── TRIAL_RUN.md    팀원용 시운전 안내 (켜는 순서, 비상 정지, 하지 말 것)
    ├── STAGE1_TUNING.md  Stage 1 실기 튜닝 기록과 최종 설정 (12-07~12-09)
    ├── DEMO_SAFETY.md  4시간 시연 안전 계획
    ├── SYSID_FIELD.md  서보 식별 실측 절차
    ├── field_runs/     현장 실행·튜닝 기록 (run 1~3, Stage 2 튜닝)
    └── archive/        지금 구조와 맞지 않는 옛 문서
```

각 폴더의 README에 빌드·실행 방법과 파일별 역할이 있습니다.

## 빠르게 시작하기

**STM32** (VS Code + PlatformIO, `stm32_controller` 폴더를 열기)
```bash
pio run -e rcws5 -t upload        # 5축 전체. 상단부만: -e nucleo_f401re, 서보 식별: -e sysid
```

**Raspberry Pi** (PC에서 한 줄. `~/rcws_live`에 받아 빌드·시험하고 시작 페이지 서비스를 설치)
```bash
ssh -t <사용자>@rcwspi.local "curl -fsSL https://raw.githubusercontent.com/pgy819/capstone_project/main/tools/pi/deploy.sh | bash"
```
- 시작/종료 페이지 `http://<pi>:8000/`, 조작 화면 `http://<pi>:8080/` (휴대폰 대응)
- 조작 화면: 대상 포착·전환·추적 중지, 자동/수동, 조그, 홈 복귀, 비상정지, 레이저 ON/OFF, 상태·로그
- 인증이 없으므로 같은 LAN에서만 씁니다

**기구**: [mechanical/README.md](mechanical/README.md)의 "다시 만들기"

## 버전과 태그

버전은 폴더 복사가 아니라 **커밋과 태그**로 남깁니다. 태그를 받아 그 시점 전체를 볼 수 있습니다: `git checkout <태그>` (돌아오기: `git checkout main`).

| 태그 | 날짜 | 내용 |
| :--- | :--- | :--- |
| `stage1-v1-python` | 10/12 | Python 비전 + 2D 칼만 + 8 B UART + STM32 PD (첫 구현) |
| `stage1-v2-cpp` | 10/27 | C++ 비전 런타임으로 교체 (Python 지터가 120 fps 예산 초과) |
| `stage1-v3-det-tuning` | 11/4 | YOLO 전처리 고속화, 검출기 A/B 도구 |
| `stage1-v3.1-run2` | 11/6 | 현장 run 2 수정 병합 |
| `stage1-v4-scenarios` | 11/19 | 추적 시나리오 A~J: 다중 트랙, 화질·조준 게이트, STM32 안전 감시 |
| `stage1-v4.1-link-web` | 11/22 | 패킷 v2 양방향 링크, 웹 조작 화면, 정면 보정 |
| `stage2-fw-v1.0` | 11/29 | Stage 2 수평 유지 펌웨어 완성 (자동 튜닝, ±6° 재튜닝) |
| `mech-v0.4`, `mech-v0.6.2` | 11/2, 11/12 | 상단 짐벌 초기 버전 |
| `archive-before-cleanup` | 12/2 | **저장소 정리 직전.** 모든 기구 버전 폴더와 옛 폴더 구조(`rcws_stage1/`)가 그대로 있음 |
| `mech-stage1-v0.9.2s-b`, `mech-stage2-v0.9`, `mech-integrated-v2.0` | 12/2 | 정리 후 현재 기구 3종 |
| `mech-final-v1` | 12/6 | 최종 기구(통합 v2.0e): 크랭크 핀 이중 너트, 서보 요람 미는 나사, 플랫폼 케이블 구멍 확대 |
| `stage1-tuned-1208` | 12/8 | Stage 1 실기 튜닝 완료 (K 6, FF, 가변 K, 발진 감시) — [docs/STAGE1_TUNING.md](docs/STAGE1_TUNING.md) |
| `integrated-v1` | 12/10 | 5축 통합 동작 확인 (Best 조준, 서보 P 64, Stage 2 재튜닝), 전시 화면 |

**되돌리기:** 하단부 웹 표시를 합치기 직전 상태는 태그 `integrated-v1`입니다. 문제가 있으면 `git checkout integrated-v1` 후 STM32 업로드·Pi 배포.

### 작업 규칙
- 평소에는 `main` 하나에서 작업하고 커밋합니다.
- 버전이 하나 끝나면 태그를 붙입니다: `git tag stage1-v5-tuned` → `git push origin --tags`
- 해 보고 버릴 수도 있는 실험만 브랜치로 합니다: `git switch -c try-xxx` → 좋으면 `git switch main` + `git merge try-xxx`, 아니면 `git branch -D try-xxx`

## 배선 (우리 배선 v1 — 전체 표는 docs/PINMAP.md §0)

* **RPi 5 ↔ STM32 (USART6, 115,200 bps, 8N1, 패킷 v2)**
  * RPi `GPIO 14 (Pin 8, TXD)` → STM32 `PC7 (USART6_RX)` (`DMA2_Stream1` Circular)
  * RPi `GPIO 15 (Pin 10, RXD)` ← STM32 `PC6 (USART6_TX)` (상태 프레임 50 Hz, `DMA2_Stream6`)
  * RPi `GND (Pin 6)` → STM32 `GND` **(공통 접지 필수)**
  * Pi 쪽: `/boot/firmware/config.txt`에 `enable_uart=1`, 직렬 콘솔 끄기, 사용자 `dialout` 그룹. 실행 `--uart /dev/serial0`
* **STM32 ↔ Feetech 서보 버스 (USART1, 1,000,000 bps)**
  * STM32 `PA9 (USART1_TX)` → FE-URT-1 시리얼 버스 보드 (`DMA2_Stream7` Normal)
  * STM32 `PA10 (USART1_RX)` ← FE-URT-1 시리얼 버스 보드
* **레이저 HW-493:** S → STM32 `PA8 (D7)`, `-` → GND (웹 ON/OFF). 전체 배선은 [docs/PINMAP.md](docs/PINMAP.md) §0 "우리 배선 v1"
  * 서보 ID: Pan = 2, Tilt = 1 (팀 배정). 부팅 때 두 서보를 위치 모드(모드 0)로 되돌림
* 서보 구동 범위 제한 (v1): Pan `1024 ~ 3072` (±90°), Tilt `1365 ~ 2730` (±60°)

## 개발 제약
- 모델 학습·HEF 재컴파일은 하지 않습니다. 검출기는 Hailo Model Zoo COCO YOLOv8s HEF로 고정합니다.
- 추가 구매가 필요한 선택은 하지 않습니다. 보유 부품과 3D 출력물로 해결합니다.
