# mechanical — 기구 (CadQuery → CATIA STEP / 3D 프린팅 STL)

모든 형상은 파이썬(CadQuery) 생성기로 만듭니다. 생성기가 원본이고, `release/`의 STEP·STL은 그 결과물입니다.

## 현재 버전

| 구성 | 버전 | 상태 | 출력 묶음 | 설명서 |
|---|---|---|---|---|
| Stage 1 상단 2축 짐벌 | **v0.9.2-S 플랜 B** (하판 ㄴ자 날개에 STM32, 레이저 받침, 카메라 M2 × 4) | 제작 완료, 미세 치수 조정 중 | `release/stage1_upper_2axis/` | [docs/STAGE1_GIMBAL_PLAN_B.md](docs/STAGE1_GIMBAL_PLAN_B.md) |
| Stage 2 하단 3축 수평 유지 (3-RRS) | **v0.9** (열린 서보 요람, 받침판 168 mm) | 제작 완료, 미세 치수 조정 중 | `release/stage2_lower_3axis/` | [docs/STAGE2_PLATFORM.md](docs/STAGE2_PLATFORM.md) |
| Stage 1 + 2 통합 하우징 | **v2.0** (164 mm 하우징, Nucleo 앞벽 세움, 꾸밈 D01~D04) | 설계 완료 | `release/full_5axis/` | [docs/INTEGRATED.md](docs/INTEGRATED.md) |

공통 출력·조립 요령(혼 게이지, 나사 안내 구멍 쿠폰)은 [docs/PRINT_GUIDE.md](docs/PRINT_GUIDE.md)에 있습니다.

## 폴더

```
mechanical/
├── generators/          생성기 (서로 import하므로 한 폴더에 둠)
├── release/             현재 버전의 출력 묶음 (01_CATIA STEP, 02_PRINT STL + print_list.csv, 03_DOCS 검사 결과·3D 뷰어)
│   ├── stage1_upper_2axis/   Stage 1 상단 2축(Pan/Tilt) 짐벌
│   ├── stage2_lower_3axis/   Stage 2 하단 3축(3-RRS) 수평 유지 플랫폼
│   └── full_5axis/           Stage 1 + 2 통합 5축 최종 기구 (하우징 포함)
├── docs/                구성별 설명서 (버전별 변경 이유 포함)
└── viewer/              3D 뷰어 HTML 템플릿
```

| `generators/` 파일 | 역할 |
|---|---|
| `gimbal_v03.py` | 짐벌 기본 형상·치수 라이브러리 (서보·혼·카메라·Pi 치수, 공통 도형 함수). 이름의 v03은 처음 만든 버전이고, 지금도 계속 갱신됨 |
| `gimbal_print.py`, `explore_v03.py` | 출력용 분할·공차, 설계공간 탐색에서 확정된 변수 (위 라이브러리가 사용) |
| `gimbal_v092s.py` | **Stage 1 짐벌 생성기** (`V092S_MODE=L` = 플랜 B) |
| `s2_kin.py` | Stage 2 3-RRS 역기구학·설계 검토 (`s2_kin.json` 출력). STM32 `stage2_kin.c`의 원본 |
| `stage2.py` | **Stage 2 플랫폼 생성기** (Stage 1 짐벌 STEP을 위에 얹어 간섭 검사) |
| `integrated.py`, `deco_v20.py`, `integrated_v20.py` | **통합 하우징 생성기** (`integrated_v20.py`가 진입점, 꾸밈 포함) |
| `publish_v092s.py`, `publish_s2v09.py`, `publish_i20.py` | 3D 뷰어 HTML 만들기 |

## 다시 만들기

```bash
pip install -r requirements.txt
cd src
V092S_MODE=L python gimbal_v092s.py      # 1) release/stage1_upper_2axis/        (Windows PowerShell: $env:V092S_MODE="L"; python gimbal_v092s.py)
python s2_kin.py                         # 2) s2_kin.json (역기구학 치수가 바뀌었을 때만)
python stage2.py                         # 3) release/stage2_lower_3axis/     (1이 먼저 있어야 함)
python integrated_v20.py                 # 4) release/full_5axis/
python publish_s2v09.py                  #    뷰어 (선택)
```

생성기는 `release/` 아래 묶음 폴더를 **지우고 새로 만듭니다.** 손으로 넣은 파일은 묶음 안에 두지 말고 `docs/`에 두세요.

## 버전 관리 규칙

- 새 버전은 **같은 파일을 고쳐서 커밋**합니다. `stage2_v10_src/`처럼 폴더를 복사하지 않습니다.
- 출력·조립까지 마친 버전은 태그를 붙입니다: `git tag mech-stage2-v1.0` → `git push origin --tags`
- 지난 버전 꺼내기: `git checkout <태그> -- mechanical` (작업 폴더에만 꺼냄, 끝나면 `git checkout main -- mechanical`)

## 지난 버전

2026-12-02 정리 전까지의 모든 버전 폴더(상단 v0.1~v1.0 후보, Stage 2 v0.1~v0.8, 통합 v1.0~v1.4, 각 STEP·STL·zip)는 태그 **`archive-before-cleanup`**에 그대로 있습니다.

```bash
git checkout archive-before-cleanup -- mechanical/stage2_v05_package     # 예: Stage 2 v0.5 출력 묶음만 꺼내기
```

| 구성 | 버전 | 날짜 | 주요 변경 |
|---|---|---|---|
| 상단 | v0.1~v0.4 (태그 `mech-v0.4`) | 10/30~11/2 | 초안, 6806 베어링 지지, 설계공간 탐색(48개 후보), 출력용 분할 |
| 상단 | v0.5~v0.6.2 (태그 `mech-v0.6.2`) | 11/9~11/12 | 관통 볼트, 플렉셔 Pan → 베어링 제거·혼 직결, 조립 단순화 |
| 상단 | v0.7~v0.9.2 | 11/14~11/16 | 출력 오차에 둔한 결합, 카메라 FPC를 Pan 축으로, Pan ±130° |
| 상단 | v0.9.2-S / 플랜 B | 11/16~12/02 | 단독형(전자부품 탑재), STM32 자리 2안 → 플랜 B 제작, 레이저 받침, 카메라 4점 고정 |
| 상단 | v1.0 후보 | 11/16 | Pi를 Pan 회전부에 (채택 안 함) |
| Stage 2 | v0.1~v0.3 | 11/20~11/23 | 3-RRS 첫 설계, 체결부 귀, 크랭크 핀 M3 × 12 |
| Stage 2 | v0.5~v0.8e | 11/23~11/28 | 로드 목 보강, IMU BNO055 → BNO085, 받침판 축소, 핀 슬리브 돌림 방지 |
| Stage 2 | v0.9 | 12/02 | 서보 요람 열기, 받침판 168 mm |
| 통합 | v1.0~v1.4-I | 11/26~11/28 | Stage 1 + 2 한 몸 하우징, 드라이버·Pi 배치, BNO085 반영 |
| 통합 | v2.0 | 12/02 | 출력 크기(164 mm)에 맞춤, Nucleo 앞벽, 꾸밈 부품 |

버전마다의 상세 변경 이유는 각 설명서(`docs/`)의 "vX.Y 변경" 절에 남아 있습니다.
