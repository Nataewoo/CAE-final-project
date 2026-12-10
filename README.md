# BrakeThru — 전기차 회생·마찰 협조제동

**2026 Fall CAE 교과목 최종 프로젝트 · 미래자동차공학과**

전기차가 멈추기 직전 회생제동이 줄어들면 마찰제동이 그만큼 토크를 이어받아야 한다. 두 응답의 타이밍이 어긋나면 차가 꿀렁이고, 접지력이 낮은 노면에서는 ABS의 토크 조절도 감속 변동에 영향을 준다. 우리는 **저마찰 노면에서 슬립과 저크를 줄이면서 회생제동을 활용하는 제동 시스템**을 만들고자 했다.

**System A**는 유압 브레이크와 룰 기반 ABS, **System B**는 전자기계식 브레이크(EMB)와 연속 슬립 PI ABS를 사용한다. 차체, 타이어, 회생모터·배터리, 회생·마찰 협조제어는 공유했다.

[최종 발표자료 PowerPoint](presentation/CAE%20Final%20Project_fin.pptx)

## 어떻게 해석했나

1. **One Wheel**에서 타이어의 슬립과 휠 회전, 회생토크, EMB 압착력이 서로 어떻게 영향을 주는지 검토했다. 시작 모델의 일상 감속과 급제동 시험에서 블렌딩과 슬립 제어의 동작을 각각 확인했다. [One Wheel Modeling Analysis](docs/Simulink_One_Wheel_Modeling_Analysis.md)
2. **Full Car**에서는 차체 종방향 운동과 전후 하중이동을 추가했다. Tesla Model Y의 제동 승차감에 관한 후기를 계기로 CarMaker의 Model Y 후륜구동 데모를 기준 차량으로 택했다. 데모에서 질량·축거·관성·감속비를 추출해 모델에 반영하고, 근거가 다른 시험 및 제어기 설정은 구분해 기록했다. 제동 중 후륜 하중이 줄어드는 상황에서 단일 뒷모터가 맡을 회생토크와 앞뒤 마찰토크를 계산했다. [Full Car Modeling Analysis](docs/Simulink_Full_Car_Modeling_Analysis.md) · [CarMaker 파라미터와 리플레이](docs/CarMaker_Parameter_Extraction_and_Replay.md)
3. **COMSOL**에서는 1D 평판의 정상 전도 문제를 해석해 약형과 열유속 부호를 검산했다. 이후 Simulink 전륜 좌측 휠의 제동토크와 각속도로 발열을 구해 회전 로터·패드의 3D 열응답을 비교했다. 압착력과 회전속도로 Archard 상대 마모 지표도 계산했다. [COMSOL FEM Analysis](docs/COMSOL_FEM_Analysis.md)

## 무엇을 확인했나

초기속도 60 km/h, 목표 감속도 4.0 m/s²의 직진 제동을 비교했다. 고마찰 노면(μ=0.9)에서는 두 시스템 모두 ABS가 개입하지 않았고 감속·저크·온도 응답이 비슷했다. 저마찰 노면(μ=0.2)에서는 시스템 B가 목표 슬립을 더 잘 따라갔다.

| 저마찰 시험 지표 | System A | System B |
| --- | ---: | ---: |
| ABS 활성 슬립 RMSE | 0.07600 | 0.00991 |
| 제동 중 RMS 저크 (m/s³) | 4.95 | 1.05 |
| 저속 전환 RMS 저크 (m/s³) | 6.211 | 0.068 |
| 정지거리 (m) | 95.97 | 83.60 |
| 배터리 회수량 (Wh) | 33.26 | 28.59 |

저마찰에서 B의 앞왼쪽 디스크 피크는 2.82 °C 낮았고 패드 피크는 8.10 °C 높았다. 상대 마모 추정치는 11.58% 증가했다. 이번 직진 제동 조건에서는 회수에너지와 마모의 불리함보다 슬립 추종, 정지거리, 저속 전환 저크를 우선해 **EMB + 연속 슬립 PI ABS + 회생·마찰 협조제동(System B)**을 선택했다. 정차 직전 ABS 해제와 실제 장치·재료 물성 검증은 후속 과제다. [Simulink 결과표](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/AB_metrics.csv) · [COMSOL 결과표](COMSOL/results/Case_Summary.csv)

## 파일과 실행

| 자료 | 열어볼 파일 |
| --- | --- |
| MATLAB/Simulink R2026a | [One Wheel](MATLAB-Simulink/01-One-Wheel), [Full Car V1–V3](MATLAB-Simulink/02-Full-Car), [최종 제출 모델](MATLAB-Simulink/03-Submission), [발표 결과 일괄 실행](MATLAB-Simulink/04-Study-60kmh/run_all_cases.m) |
| COMSOL Multiphysics 6.4 | [노면별 A/B 모델과 실행 방법](COMSOL/README.md), [1D Weak Form 검산](COMSOL/WeakForm_1D_Check.mph) |
| CarMaker | [차량 파라미터 추출표](CarMaker/Demo_Tesla_Y_Custom_Parameters.xlsx), [μ=0.9 리플레이](CarMaker/mu09_Visualization.mp4), [μ=0.3 리플레이](CarMaker/mu03_Visualization.mp4) |

```bash
git lfs install
git clone https://github.com/Nataewoo/CAE-final-project.git
cd CAE-final-project
git lfs pull
```

네 대용량 COMSOL 모델과 Simulink 원시 CSV는 Git LFS로 받는다. MATLAB에서 발표 조건을 재현하려면 `MATLAB-Simulink/04-Study-60kmh`를 현재 폴더로 열고 `run_all_cases`를 실행한다. COMSOL 모델과 영상의 노면 조건은 각 분석 문서에서 확인할 수 있다.

## 팀 BrakeThru

| 팀원 | 역할 |
| --- | --- |
| **김차니** · 팀장 | MATLAB/Simulink 차량·제동 모델링, 회생·마찰 협조제어, 시뮬레이션 성능 비교 |
| **나태우** · 팀원 | COMSOL 디스크·패드 열해석과 상대 마모 평가, CarMaker 파라미터 추출 및 주행 시각화 |
