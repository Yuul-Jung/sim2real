# 심투리얼(Sim-to-Real) 테크트리 — 라인 로봇으로 배우는 시뮬레이션에서 실기까지

소형 라인 로봇 한 대로 시뮬레이터 모델링부터 리얼리티 갭 측정, 시스템 식별, 도메인 랜덤화, 정책 학습, 갭을 줄이는 제어 구조, MCU 배포까지 심투리얼의 전 과정을 12장으로 실습하는 학습 안내서입니다. 모든 예제는 무료 Python 시뮬레이터(MuJoCo·PyBullet)로 CPU에서 실행됩니다.

- 첫 화면: [`dist/index.html`](dist/index.html)

## 📘 교육용 HTML 공통 제작 규칙

이 저장소의 교육자료(웹페이지·강의 HTML)는 [Yuul-Jung 교육용 HTML 공통 표준](https://github.com/Yuul-Jung/rule_md/tree/main/web/education-html)을 적용합니다.

- [제작 규칙](https://github.com/Yuul-Jung/rule_md/blob/main/web/education-html/STANDARD.md)
- [다른 저장소 적용 안내](https://github.com/Yuul-Jung/rule_md/blob/main/web/education-html/INTEGRATION.md)
- [기준 디자인 사례](https://github.com/Yuul-Jung/ai-agent-engineering)

공통 책장 이미지, 컴팩트한 상단 배너, 좌측 전체 장/절 탐색, 모바일 메뉴, 파일 버전 및 검증 기준을 따릅니다.

## 테크트리

| 단계 | 장 | 제목 | 핵심 결과 |
|---|---|---|---|
| 1 바탕 | 1 | 심투리얼 개요와 실습 환경 | 시뮬레이터에서 잘 도는 PID가 가상 실기에서 이탈 |
| | 2 | 차동구동 로봇 모델 | 기구학 ↔ MuJoCo 대조, 유효 바퀴 간격 |
| | 3 | 센서·액추에이터 모델 | 라인 센서 응답, DC 모터 계단 응답 |
| 2 시뮬레이터 제어 | 4 | PID 라인트레이서 | 시뮬레이터 기준 최고 이득 |
| | 5 | PyBullet 교차 검증 | 여유 없는 이득은 시뮬레이터마다 결과가 갈림 |
| 3 갭 줄이기 | 6 | 리얼리티 갭 측정 | 갭 지표, 한 항목씩 민감도 |
| | 7 | 시스템 식별 | 숨은 값 5개를 1 % 안팎으로 식별 |
| | 8 | 도메인 랜덤화 | 무작위 30대 성공률 86.7 → 96.7 % |
| 4 학습 정책 | 9 | 정책 학습(CEM) | 82개 가중치 신경망 정책 |
| | 10 | 랜덤화 정책 전이 | 가상 실기 완주율 0 → 100 % |
| 5 실기 이식 | 11 | 갭을 줄이는 제어 구조 | 바퀴 속도 루프로 평균 갭 1.52 → 0.25 m |
| | 12 | MCU 배포와 실기 절차 | 정수 C 코드, Python과 출력 완전 일치 |

## 가상 실기

실제 로봇 대신 **숨은 값을 가진 대역 로봇**(`code/s2r_lib.py`의 `virtual_real_params`)을 씁니다. 무게·바퀴·마찰·모터 저항·데드존·좌우 편차·배터리·지연·센서 감도와 바탕값이 시뮬레이터 기본값과 다릅니다. 정답을 알고 있으므로 각 방법이 얼마나 맞혔는지 채점할 수 있습니다. **실제 하드웨어 결과는 미검증**이며, 12장에 실기 시험 절차와 기록 형식(CSV)을 둡니다.

## 폴더

| 폴더·파일 | 내용 |
|---|---|
| `content_src/chNN.md` | 장 원고 (여기를 고침) |
| `content/chNN.md` | 코드·실행 결과를 펼친 원고 (생성물) |
| `code/s2r_lib.py` | 공통 부품: 파라미터·트랙·MJCF·센서·모터·PID·주행·랜덤화·정책 |
| `code/chNN_*.py` | 장별 실습 코드 (`# %% CODE NN` 블록) |
| `code/out/*.json` | 블록별 실제 실행 결과와 실행 환경(`env.json`) |
| `code/policies/` | 9·10장 학습 정책 가중치 |
| `code/firmware/` | 12장에서 생성한 C 코드(`line_follower.c/.h`, `test_main.c`) |
| `code/logs/` | 12장 실기 기록 형식 예시(CSV) |
| `figures/` | 본문 그림 SVG (실행 결과 그림 + `tools/make_figures_ch01.py`) |
| `tools/` | 블록 실행·원고 펼치기·그림 생성 도구 |
| `dist/` | 배포용 HTML (첫 화면 + 장별 `_vNN.html`) |

## 다시 만들기

```bash
python3 -m pip install -r requirements.txt
python3 tools/run_blocks.py code/s2r_lib.py
for f in code/ch*.py; do python3 tools/run_blocks.py "$f"; done   # 9·10장 학습 포함 약 25분(2코어 CPU)
(cd tools && python3 make_figures_ch01.py)
python3 tools/expand_code.py           # content_src → content
python3 build.py                       # dist/ 생성
```

10장은 9장이 저장한 `code/policies/policy_nominal.npy`를 씁니다. 장 순서대로 실행합니다.

## 검증 (v01)

| 항목 | 판정 | 내용 |
|---|---|---|
| 코드 실행 | 통과 | 12장 57블록 + 공통 부품 9블록을 Python 3.13 · MuJoCo 4.0.1 · PyBullet 3.2.7 · NumPy 2.5(CPU)에서 실행, 본문 결과는 실행값 그대로 |
| C 코드 | 통과 | gcc 13.3 `-Wall -Wextra` 경고 0, 600주기 출력이 Python 정수판과 완전 일치 |
| 화면 | 아래 배포 점검 참조 | 1366 · 390px 가로 넘침·스크립트 오류 점검 |
| 실제 로봇 | 미검증 | 가상 실기 결과이며 실제 하드웨어 확인 전 |
| MCU 실행 시간 | 미검증 | 대상 MCU에서 측정 필요 |
