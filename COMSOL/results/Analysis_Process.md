# COMSOL 해석 과정

지배방정식, 1D 약형 유도와 수치 검산, 3D FEM 및 열수지는 [COMSOL FEM Analysis](../../docs/COMSOL_FEM_Analysis.md)에 정리했다.

## 1. Simulink 입력과 분석 범위

원본은 MATLAB/Simulink [strong_brake_20261128_152000](../../MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000) 실행이다. 초기속도 60 km/h, 목표 감속도 4.0 m/s², 공통 회생–마찰 Blending, 노면 마찰계수 0.9 및 0.2 조건을 사용한다. A-09/B-09와 A-02/B-02를 각각 같은 노면 내에서 비교한다.

1. AB_metrics.csv에서 케이스 번호, 노면 μ, ABS 개입 시간을 읽는다.
2. raw의 시계열에서 페달 입력 1.000 s와 각 케이스의 첫 standstill 시각을 찾는다. COMSOL에는 페달 입력을 0 s로 옮긴 시간을 사용한다. Simulink 요약의 정차 시간은 차속 문턱으로 계산되므로 standstill 시각과 약 2 ms 차이가 난다.
3. COMSOL 연계 CSV의 실제 마찰토크와 휠 각속도에서 P(t) = |T_friction(t)·ω(t)|를 계산한다. 각 바퀴의 P(t)를 적분해 누적 에너지 열과 비교하고, 네 바퀴 합은 AB_metrics와 맞춘다. 네 케이스의 앞륜 좌우 각속도·토크·압착력 이력이 같고, 앞륜 에너지 비중이 96.4–98.4%이므로 FL을 대표로 해석한다.
4. 보간은 1 ms 간격을 기본으로 하고, 최대 출력과 정차 시점의 표본을 포함한다. 각 노면 폴더의 **A_FL_import.csv**, **B_FL_import.csv**가 실제로 모델 안에 포함된 입력이다. **results/mu_*/analysis_process/Wheel_Load_Verification.csv**에는 네 바퀴 에너지 대조 결과가 있다.

## 2. 지배방정식과 약형

회전하는 디스크의 공간좌표계 열방정식은 ρcₚ(∂T/∂t + u·∇T) − ∇·(k∇T) = 0이다. 회전축이 z일 때 디스크는 u = (−ωy, ωx, 0), 패드는 u = 0이다. 시험함수 w를 곱해 전도항을 부분적분하면 ∫Ω ρcₚw(∂T/∂t + u·∇T) + ∫Ω k∇w·∇T = ∫Γ w q_in을 얻는다. q_in은 고체에 들어오는 방향을 양으로 둔다.

**WeakForm_1D_Check.mph**는 COMSOL 폴더에 있는 별도 1D 평판 검산 모델이다. 직접 입력한 Weak Form PDE, 내장 Heat Transfer, 이론해의 가열면 온도는 41.00 °C였다. 이번 3D 모델은 Heat Transfer in Solids를 사용했다.

## 3. COMSOL 모델에서 확인할 항목

| 모델 트리 | 설정 및 의미 |
| --- | --- |
| Global Definitions → Parameters | 노면 μ, 시작속도, 정차 시각, 치수, 열경계 입력 |
| Global Definitions → Simulink FL Test2 | P(t), ω(t), F_clamp(t)의 선형 보간. 입력 CSV가 모델에 포함됨 |
| Geometry | 외경 355 mm, 전체 두께 25 mm 기준의 솔리드 대체 로터. 축방향 절반과 10 mm 두께의 예제 패드 한쪽 |
| Heat Transfer → Translational Motion | 디스크에 실제 각속도로 계산한 회전 속도를 적용 |
| Heat Transfer → Friction heating and partition | P(t)는 양면 합계이므로 한 면에 P(t)/2. 접촉 열전도도 1,500 W/(m²·K)와 기본 Charron 열분배 사용 |
| Heat Transfer → Ambient cooling | 초기·외기온도 20 °C. 대류 25와 선형화 복사 3 W/(m²·K) 합산. 대칭면 열유속 0 |
| Mesh | 스윕 메시 3,248개 요소, 두께 방향 4층. A/B와 두 노면에 같은 메시 설정 |
| Study → Time Dependent | A/B 각각 정차까지 계산. 최대 BDF 시간 간격 20 ms, 결과 출력도 기본 20 ms. 정확한 정차 시점 추가 |
| Results → 3D temperature / Interface temperature | 디스크·패드 온도 분포와 접촉면 온도. 각 A/B 그림은 그 시스템의 디스크 피크 시점이며, 같은 노면의 두 그림은 공통 색상 범위 |
| Results → Tables → Test2 thermal history | 시간별 최고·체적 평균 온도, 입열, 저장 에너지와 외부 열손실. 에너지 항은 절반 모델 결과를 2배 해 한 바퀴 기준으로 출력 |

통풍로·실제 패드 윤곽·허브 방열은 간소화했다. 재료 물성과 대류계수는 두 모델에 공통으로 적용한 가정값이다. 압착력은 입력과 결과 표에 보존했다. 실제 접촉압 분포와 마모계수를 쓰는 마모 깊이 계산은 후속 해석이다.

## 4. 결과 검산과 재실행 자료

**Case_Summary.csv**에 두 노면의 A/B 최고온도, 발열 피크, 누적 마찰에너지, 입열 검산과 에너지 수지 잔차를 모았다. 노면별 **analysis_process**에서 입력 메타데이터, 변환 검산과 COMSOL 원본 평가표를 확인할 수 있다.

전처리와 배치 실행에 필요한 파일, 설치 경로, 재실행 명령은 [COMSOL 실행 안내](../README.md)에 정리했다.

- μ=0.9는 [System A](../mu_09/09SystemA.mph)와 [System B](../mu_09/09SystemB.mph) 모델을 연다.
- μ=0.2는 [System A](../mu_02/02SystemA.mph)와 [System B](../mu_02/02SystemB.mph) 모델을 연다.

## 5. 결과 비교

| 노면 μ | 시스템 | 앞왼쪽 마찰에너지 | 디스크 피크 | 패드 피크 |
| ---: | --- | ---: | ---: | ---: |
| 0.9 | A | 97.76 kJ | 90.45 °C | 288.30 °C |
| 0.9 | B | 97.97 kJ | 90.73 °C | 288.81 °C |
| 0.2 | A | 65.35 kJ | 52.93 °C | 120.73 °C |
| 0.2 | B | 72.92 kJ | 50.10 °C | 128.83 °C |

COMSOL 누적 입열과 Simulink 입력의 최대 차이는 0.10%였다. μ=0.9에서는 A/B의 피크 차이가 0.52 °C 이하였다. μ=0.2에서는 B의 순간 마찰발열 피크가 A보다 낮았지만, 앞륜 누적 발열량은 약 11.6% 더 컸다. B의 디스크 피크는 2.82 °C 낮고 패드 피크는 8.10 °C 높았다.

표의 온도는 단순화한 형상과 일정 물성에서의 예측값이다. 이번에는 한 가지 메시와 최대 시간 간격으로 계산했으며, 극값의 수치 수렴과 고온 물성은 별도의 검증 항목이다.
