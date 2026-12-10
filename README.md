# BrakeThru — 전기차 회생·마찰 협조제동

**2026 Fall CAE 교과목 최종 프로젝트 · 미래자동차공학과**

전기차가 브레이크를 밟아 감속할 때, 특히 정차 직전에 회생제동에서 마찰제동으로 넘어가는 순간에 차가 꿀렁이는 이유가 궁금했다. 회생토크가 먼저 빠지면 제동력이 잠깐 부족해지고, 마찰토크가 너무 일찍 들어오면 두 토크가 겹친다. 접지력이 낮은 노면에서는 ABS가 토크를 반복해서 풀고 다시 올리는 과정도 감속 변동에 영향을 준다.

우리가 만들고자 한 건 **회생제동을 활용하면서도 저마찰 노면에서 바퀴 슬립과 제동 저크를 줄이는 통합 제동 시스템**이다. 압착력을 연속적으로 제어하는 전자기계식 브레이크(EMB)에 슬립 PI ABS를 붙이고, 같은 회생·마찰 협조제어를 사용하는 유압식 기준 시스템과 비교했다.

| 비교 항목 | System A | System B |
| --- | --- | --- |
| 마찰제동 액추에이터 | 유압식 브레이크 | 전자기계식 브레이크(EMB) |
| ABS | Apply / Hold / Release 룰 기반 | 목표 슬립률을 추종하는 연속 슬립 PI |
| 공통 조건 | Tesla Model Y RWD 기반 종방향 차량·타이어 모델, 후륜 회생모터, 배터리 한도, 회생·마찰 블렌딩 | A와 동일 |

[최종 발표자료 PowerPoint](presentation/CAE%20Final%20Project_fin.pptx) · [Simulink 결과표](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/AB_metrics.csv) · [COMSOL 결과표](COMSOL/results/Case_Summary.csv)

## 1. One Wheel에서 먼저 확인한 것

차체와 휠을 연결하는 가장 작은 모델부터 만들었다. 초기 모델은 등가 질량 450 kg과 휠 관성 1.4 kg·m²를 가진 ¼차량이다. 타이어 제동력 $F_x$는 차체를 감속시키고, 휠에는 굴림 방향 토크 $r_w F_x$를 만든다. 반대 방향으로 작용하는 제동토크 $T_b$를 빼면 휠 각가속도가 나온다.

$$
m_q \dot v=-F_x, \qquad J_w\dot\omega_w=r_w F_x-T_b, \qquad
\lambda=\frac{v-r_w\omega_w}{\max(v,v_\varepsilon)}
$$

슬립률 $\lambda$를 정규화한 Burckhardt 마찰 곡선에 넣고 노면 마찰계수와 수직하중을 곱해 $F_x$를 구했다. 제동토크를 올릴수록 슬립이 커지지만, 마찰 곡선의 피크를 넘으면 타이어의 종방향 힘은 오히려 줄어든다. 이 폐루프를 먼저 만들어 가속페달 해제, 회생 한도 급감, 저마찰 급제동, 노면 전환에서 제어가 어떻게 작동하는지 살폈다. 초기 모델의 A–D는 EMB를 공통으로 두고 블렌딩과 ABS 조합을 바꾼 시험 이름이다. 이후 Full Car에서 A/B를 유압식과 EMB 조합의 이름으로 사용했다. [One Wheel 모델과 시험 방법](MATLAB-Simulink/01-One-Wheel/simulink/README.md)

Full Car에서는 왜 EMB에 연속 슬립 제어를 붙였는지도 비교 설계에 반영했다. A의 단계식 유압 ABS는 압력을 올리고 유지하고 푸는 방식으로 작동한다. B는 슬립 오차가 작아질 때까지 허용토크를 연속값으로 조정하므로, 모터 전류와 압착력을 제어해 그 명령을 추종하는 EMB를 선택했다. [Pretagostini et al., 휠 슬립 제어와 액추에이터](https://doi.org/10.1109/ACCESS.2020.2965644)

- **A — 유압식.** 요구토크를 압력 명령으로 바꾸고 압력 지연·상승 및 하강 응답을 거쳐 피스톤 압착력을 계산했다. ABS는 슬립이 0.10 미만이면 토크를 올리고, 0.10~0.14에서는 유지하며, 0.14를 넘으면 내린다.
- **B — EMB.** 요구토크를 목표 압착력으로 환산하고 모터 전류·회전 상태를 제어했다. 감속기와 스크루가 회전각을 직선변위로 바꾸며, 패드 간극 0.25 mm를 지난 뒤 비선형 강성으로 압착력이 생긴다. ABS는 목표 슬립 0.12와의 오차로 허용토크를 매 1 ms마다 갱신하는 증분형 PI다. 게인은 $K_p=2200$, $K_i=6500$으로 설정했다.
- **공통 마찰부.** 두 액추에이터에 같은 패드 마찰계수 0.38과 유효 마찰반경 0.125 m를 썼다. $T_f=2\mu_p r_{\mathrm{eff}}F_c$에서 $F_c$는 패드 한 면의 압착력이다. 최대 압착력 16 kN을 공통 적용해 두 방식 모두 바퀴당 최대 1,520 N·m가 되도록 했다. [최종 모델 파라미터](MATLAB-Simulink/03-Submission/brake_compare_parameters.m)

## 2. Full Car로 확장하고 기준 차량을 정한 과정

네 바퀴(FL·FR·RL·RR)에 회전 상태, 타이어, 액추에이터, ABS를 각각 두고 타이어 제동력의 합으로 차속을 계산했다. 감속할 때는 종방향 가속도를 필터링해 전륜에 $\Delta F_z=-mha_{x,f}/L$만큼 하중을 더하고 후륜에서 같은 양을 뺐다. 후륜에 남은 하중으로 회생에 사용할 수 있는 접지 한도를 다시 계산한다. 차체 종방향 운동과 전후륜 하중 계산에는 MathWorks의 차량 모델을 참고했다. [Vehicle Body 1DOF Longitudinal](https://www.mathworks.com/help/vdynblks/ref/vehiclebody1doflongitudinal.html)

| 모델 | 이 단계에서 구현한 것 |
| --- | --- |
| [Full Car V1](MATLAB-Simulink/02-Full-Car/V1) | 한 바퀴 모델을 4륜으로 확장했다. 50 km/h에서 페달 해제 → 브레이크 입력 → 저속 전환 → 정차 유지의 연속 주행을 구성하고, 회생은 후륜에만 배치했다. |
| [Full Car V2](MATLAB-Simulink/02-Full-Car/V2) | 후륜구동에서 유압식·룰 기반 ABS(A)와 EMB·슬립 PI ABS(B)를 같은 모델에서 비교하고 유압 응답의 빠름·기준·느림 조건을 마련했다. 차량은 1,800 kg 가정으로 시작했다. |
| [Full Car V3](MATLAB-Simulink/02-Full-Car/V3) | CarMaker 데모 기반 차량 수치와 후륜 단일 모터의 좌우 토크 공유를 반영했다. EMB에 저속 마찰토크 성형을 적용하고 전환 구간, ABS, 바퀴별 마찰 일의 로그를 추가했다. |
| [최종 비교 모델](MATLAB-Simulink/04-Study-60kmh) | V3의 성형·예측 구조를 A의 후륜에도 적용하고 두 노면에서 공통으로 활성화했다. V3의 기본 저속 시험인 50 km/h·1.8 m/s²를 60 km/h·4.0 m/s²로 바꿔 A/B의 고마찰·저마찰 네 케이스를 계산했다. |
| [최종 제출용 Simulink](MATLAB-Simulink/03-Submission) | 제출 폴더의 `CAE_Brake_ABS_system.slx`와 파라미터 파일이다. 발표 수치의 일괄 재현에는 별도로 보존한 최종 비교 모델과 `run_all_cases.m`을 사용한다. |

### Tesla Model Y RWD를 고른 이유와 적용한 수치

Model Y의 제동 승차감에 관한 차량 후기가 출발점이었다. CarMaker Basic Library에 있는 `Demo_Tesla_Y_Custom`을 쓰면 차량 파라미터를 추적할 수 있고, 단일 후륜모터로 회생하는 구조에서 **감속으로 후륜 하중이 줄어들 때 회생에 맡길 수 있는 토크가 어떻게 달라지는지** 살펴볼 수 있었다. Excel에는 355개 파라미터와 135개 표 행의 원본 키, 값, 차량 파일의 줄 번호를 기록했다. [CarMaker 차량 파라미터 추출표](CarMaker/Demo_Tesla_Y_Custom_Parameters.xlsx)

| 항목 | 초기값 또는 데모에서 읽은 값 | 최종 Simulink 적용 |
| --- | --- | --- |
| 차량 질량 | 초기 1,800 kg. 데모 차체 1,741.9 kg, 앞/뒤 휠 각 34.084/29.437 kg, 앞/뒤 캐리어 각 23.746/39.305 kg | 차체에 휠·캐리어 각 4개의 질량을 합산한 **1,995.044 kg**. 추가 탑승 하중 0 kg |
| 축거·무게중심 | 초기 축거 2.90 m, 무게중심 높이 0.55 m, 전후 50:50 가정 | 휠 좌표 차(3.876−0.986)로 **2.890 m**. 부품 위치를 질량으로 가중평균해 **앞차축에서 1.445091 m**, **높이 0.629792 m** |
| 휠 관성 | 초기 1.4 kg·m². 데모 회전축 관성은 전륜 2.392, 후륜 2.271 kg·m² | 좌우 포함 4륜 평균 **2.3315 kg·m²/휠** |
| 타이어 반경 | 데모 타이어 255/35 R20의 명목 반경 0.34325 m | 유효 구름반경 **0.320 m**는 이전 모델 값을 유지했다. 해당 값의 주행 데이터 산출 기록은 확인되지 않았다. |
| 구동계 | `GenRear`, 후륜 모터 1개, 감속비 9.1, 차동기어 전달효율 1.0 | 데모 값 적용. 전륜 회생토크는 0이고 후륜 좌우는 한 모터의 토크를 균등하게 나눈다. |
| 마찰 액추에이터·회생 한도 | 데모 브레이크 유형 `Hyd 1` | A는 유압 기준 응답(지연 40 ms, 가압/해제 시정수 60/35 ms), B는 EMB로 구성했다. 회생 상한 650 N·m/후륜, 충전 상한 20 kW, 등가 배터리 21 kWh는 프로젝트 설정이다. |

CarMaker에서 직접 읽은 항목, 차체와 휠을 합산해 유도한 항목, 연구용 가정과 제어기 설정을 파라미터 주석에 표시했다. 이 차량 데이터는 CarMaker 데모의 모델 값이다. [최종 모델 파라미터](MATLAB-Simulink/03-Submission/brake_compare_parameters.m)

## 3. 회생·마찰 협조제동

1. **요구토크를 앞뒤로 배분한다.** 운전자 요구 감속도와 휠 회전관성을 포함한 등가 질량으로 전체 요구토크를 구한다. 후륜은 전체 요구토크, 회생 정격의 두 바퀴 합, 후륜 접지 한도의 85% 중 가장 작은 값을 받는다. 나머지를 전륜에 맡기고 차축별 토크를 좌우로 나눈다. 각 바퀴의 ABS가 그 바퀴의 허용토크를 정한다.
2. **저속에서 회생을 줄인다.** 휠 원주속도 5.0 m/s 이상에서는 저속 제한 계수가 1이다. 5.0~1.5 m/s에서는 선형으로 줄이고 1.5 m/s 이하는 0으로 둔다. 실제 회생토크에는 배터리 충전전력과 ABS 허용토크도 반영된다.
3. **마찰제동을 앞당기고 회생과의 중첩을 줄인다.** 현재 감속도로 0.18초 뒤의 차속을 예측해 그때 부족할 회생토크를 마찰제동으로 미리 보완한다. 마찰 명령이 올라갈 때는 시정수 0.05 s의 2차 필터로 완만하게 올리고, 허용토크가 떨어질 때는 현재 마찰 요구가 상한이 되도록 했다. 실제 마찰토크의 필터링한 증가율을 0.025초 앞으로 외삽(바퀴당 최대 25 N·m)해 회생 명령에서 차감한다.
4. **후륜 두 바퀴를 단일 모터로 연결한다.** 좌우 회생 요청 중 작은 값을 두 바퀴에 공통 적용한다. 축 기준 변화율 한도 ±8,000 N·m/s와 감속비를 적용한 뒤 모터축 토크가 시정수 0.025 s로 응답한다.
5. **에너지와 정차를 계산한다.** 실제 회생토크와 각속도의 곱에 효율 0.90을 적용하고 시간 적분해 배터리 측 gross 회수량을 구한다. 350 V × 60 Ah의 등가 팩, 초기 SOC 50%, 93~95% 충전 허용전력 테이퍼를 썼다. 보조장치 소비전력은 gross 회수량에 포함하지 않는다. 정차 직전 soft-stop은 차속에 맞춰 감속 요구를 낮추고, 정차 후에는 바퀴당 80 N·m로 유지한다.

A/B에서 차체, 타이어, 모터, 배터리와 블렌딩을 공유했다. 액추에이터와 ABS 방식은 함께 바뀌므로 결과는 조합 단위의 비교로 해석했다. [공통 블렌딩 변경 기록](MATLAB-Simulink/04-Study-60kmh/CHANGELOG.md)

## 4. Simulink 제동 결과

Test 2는 초기속도 **60 km/h**, 목표 감속도 **4.0 m/s²**, 페달 입력 시각 **1.0 s**로 설정했다. 네 바퀴에 같은 노면 마찰계수(μ=0.9 또는 0.2)를 적용하고, 제동 입력부터 정차까지의 응답과 저속 전환 구간을 각각 집계했다. 전환 구간은 두 후륜 중 느린 쪽의 원주속도가 처음 5.0 m/s와 1.5 m/s에 도달하는 시점으로 정했다. 슬립 RMSE는 ABS가 활성화된 구간의 목표 슬립률 0.12에 대한 오차다.

| 지표 | μ=0.9 A | μ=0.9 B | μ=0.2 A | μ=0.2 B | 저마찰에서 B의 변화 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 평균 감속도 (m/s²) | 2.50 | 2.49 | 1.30 | 1.46 | |
| ABS 개입 시간 (s) | 0 | 0 | 9.773 | 8.330 | |
| ABS 활성 슬립 RMSE | — | — | 0.07600 | 0.00991 | −87.0% |
| 전체 RMS 저크 (m/s³) | 2.12 | 2.15 | 4.95 | 1.05 | −78.7% |
| 저속 전환 RMS 저크 (m/s³) | 1.663 | 1.812 | 6.211 | 0.068 | −98.9% |
| 정지거리 (m) | 44.27 | 43.90 | 95.97 | 83.60 | −12.9% |
| 회수에너지 (Wh) | 20.07 | 19.86 | 33.26 | 28.59 | −14.0% |
| SOC 증가 (%p) | 0.096 | 0.095 | 0.158 | 0.136 | |

고마찰에서는 두 시스템 모두 ABS가 개입하지 않아 감속과 저크가 비슷했다. 저마찰에서 B는 슬립 오차가 작고 정지거리가 짧았다. 저속 전환이 매끄러웠지만, 전환이 끝난 뒤 B의 전체 최대 저크 10.90 m/s³가 발생했다. 두 모델 모두 차속 1.5 m/s 아래에서 ABS를 해제하기 때문에 정차 직전 응답은 전환 구간 결과와 별도로 봤다. [원본 지표](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/AB_metrics.csv) · [ABS·토크 상호작용 검산](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/raw/AB_interaction_checks.csv)

![저마찰 노면 A/B의 차속, 슬립률, 저크 및 에너지 비교](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/figures/Fig1_Overall_mu02.png)

[고마찰 전체 응답](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/figures/Fig1_Overall_mu09.png) · [저마찰 저속 전환 확대](MATLAB-Simulink/04-Study-60kmh/results/strong_brake_20261128_152000/figures/Fig2_Blending_mu02.png)

## 5. COMSOL 디스크·패드 열해석과 상대 마모

네 Simulink 케이스에서 전륜 좌우의 속도, 마찰토크, 압착력 이력이 일치했고 전륜이 전체 마찰에너지의 96.4~98.4%를 담당했다. 이를 근거로 앞왼쪽(FL)을 대표로 골랐다. 페달 입력을 열해석의 0초로 옮기고 첫 정차까지의 실제 마찰토크, 휠 각속도, 한쪽 압착력을 추출했다. 1 ms 격자로 입력을 만들면서 발열 피크와 실제 정차 표본도 보존했다. 한 바퀴의 마찰동력은 $|T_f\omega|$로 구하고, 디스크 절반과 패드 한 장을 모델링한 접촉면에는 그 절반을 열원으로 넣었다.

- **형상과 물성.** COMSOL의 *Heat Generation in a Disc Brake* 예제에 외경 355 mm, 해석 두께 12.5 mm의 로터와 10 mm 패드를 적용했다. 접촉 면적은 약 3,544 mm²다. 디스크/패드의 열전도율은 82/8.7 W/(m·K), 밀도는 7,870/2,000 kg/m³, 비열은 449/935 J/(kg·K)로 예제와 동일하다. [COMSOL 예제와 물성표](https://doc.comsol.com/6.4/doc/com.comsol.help.models.heat.brake_disc/brake_disc.html)
- **열경계와 해법.** 로터에는 $(-\omega y,\omega x,0)$의 회전 속도장을 주고 패드는 정지시켰다. 초기·외기 온도 20 °C, 절단면 대칭, 외기 냉각 28 W/(m²·K), 접촉 열전도도 1,500 W/(m²·K), Charron 열분배를 A/B에 공통 적용했다. 4층 스윕 메시(3,248개 체적 요소)와 최대 BDF 스텝 20 ms로 첫 정차까지 계산했다.
- **수치 검산.** 1D 평판은 약형, 내장 열전달, 해석식의 정상 가열면 온도가 41.00 °C로 일치했다. 3D 해석에서는 Simulink 마찰 일과 COMSOL 누적 입열의 최대 차이가 0.10%, 정차 시 최대 열수지 잔차가 0.001% 미만이었다. [열해석 조건과 검산](COMSOL/results/Analysis_Process.md)

| 노면 | 시스템 | FL 순간 발열 피크 (kW) | FL 누적 마찰 일 (kJ) | 디스크 피크 (°C) | 패드 피크 (°C) |
| --- | --- | ---: | ---: | ---: | ---: |
| μ=0.9 | A | 46.22 | 97.76 | 90.45 | 288.30 |
| μ=0.9 | B | 46.58 | 97.97 | 90.73 | 288.81 |
| μ=0.2 | A | 23.73 | 65.35 | 52.93 | 120.73 |
| μ=0.2 | B | 20.49 | 72.92 | 50.10 | 128.83 |

저마찰에서 B의 순간 발열 피크는 낮았지만 누적 마찰 일은 11.6% 늘었다. 같은 조건에서 디스크 피크는 2.82 °C 낮고 패드 피크는 8.10 °C 높았다. 최대온도 차이는 반올림 전 CSV를 기준으로 계산했다. [열해석 수치](COMSOL/results/Case_Summary.csv) · [저마찰 A/B 온도 이력](COMSOL/results/mu_02/Test2_FL_Thermal_Comparison.png)

마모는 Archard 법칙을 참고해 $J_w=\int F_c r_{\mathrm{eff}}|\omega|\,dt$로 비교했다. A/B에 같은 패드·디스크 재료와 비마모계수를 가정하면 상대 체적 마모비는 $J_{w,B}/J_{w,A}$로 추정할 수 있다. 고마찰에서는 B가 **+0.22%**, 저마찰에서는 **+11.58%**였다. 공통 마찰계수와 유효 반경을 쓴 이 모델에서 이 지표는 마찰 일과 비례한다. 절대 마모량과 국부 마모 깊이를 구하려면 재료별 비마모계수와 접촉압 분포가 필요하다. [Archard, Contact and Rubbing of Flat Surfaces](https://doi.org/10.1063/1.1721448)

## 6. CarMaker에서 주행을 재생한 방법

실시간 연동이 원활하지 않아 파일 기반 리플레이로 전환했다. Simulink에서 구한 종방향 위치·속도·가속도를 0.01 s 간격으로 보간해 TXT로 내보내고, CarMaker에서 위치 이력을 불러 두 차량의 감속과 정차 위치를 나란히 재생했다. 영상 조건은 **60 km/h, 목표 감속도 4.0 m/s², 노면 μ=0.9 및 0.3**이다. 정량 결과표의 저마찰 조건은 μ=0.2다. 제출 폴더에서 확인한 CarMaker 자료는 차량 파라미터 Excel과 영상 두 개다. [고마찰 영상](CarMaker/mu09_Visualization.mp4) · [저마찰 영상](CarMaker/mu03_Visualization.mp4)

## 7. 우리가 선택한 시스템

이번 시험에서는 **EMB + 연속 슬립 PI ABS + 공통 회생·마찰 블렌딩(System B)**을 선택했다. 저마찰에서 회수에너지가 줄고 상대 마모 추정치가 늘었지만, 목표 슬립 추종, 정지거리, 저속 전환 저크를 우선한 설계 목적에는 B가 더 적합했다. 특히 제동거리가 95.97 m에서 83.60 m로 줄어든 조건에서, 회수량도 33.26 Wh에서 28.59 Wh로 함께 줄었다는 점을 설계 판단에 반영했다.

결론의 범위는 균일 노면에서의 직진 제동 시뮬레이션이다. 온도 계산은 단순화한 로터 형상, 예제 물성, 일정 냉각·접촉 열전도도, 한 가지 메시와 시간 간격을 사용했다. 실제 차량으로 비교하려면 저속 ABS 해제와 soft-stop 구간의 응답, 열해석의 메시 수렴성, 실측 재료·액추에이터 파라미터를 검증해야 한다.

## 파일과 실행 방법

| 위치 | 내용 |
| --- | --- |
| [`MATLAB-Simulink/01-One-Wheel`](MATLAB-Simulink/01-One-Wheel) | 단일 바퀴 SLX, 수식, 모델 생성·실행·검증 스크립트, 시험 데이터 |
| [`MATLAB-Simulink/02-Full-Car`](MATLAB-Simulink/02-Full-Car) | V1·V2·V3 모델과 V3 중간 시험 요약 |
| [`MATLAB-Simulink/03-Submission`](MATLAB-Simulink/03-Submission) | 최종 제출용 SLX 및 파라미터 |
| [`MATLAB-Simulink/04-Study-60kmh`](MATLAB-Simulink/04-Study-60kmh) | 발표 수치 재현용 모델, 노면별 실행 스크립트와 결과 |
| [`COMSOL`](COMSOL) | 제출용 노면별 A/B MPH와 입력 CSV, 1D 검산 모델, 열해석 결과와 스크립트 |
| [`CarMaker`](CarMaker) | 데모 차량 파라미터 추출표, A/B 주행 리플레이 |
| [`presentation`](presentation) | `CAE Final Project_fin.pptx` 원본 |

```bash
git lfs install
git clone https://github.com/Nataewoo/CAE-final-project.git
cd CAE-final-project
git lfs pull
```

일반 Git 파일 크기 제한을 넘는 네 COMSOL 모델과 큰 Simulink 원시 CSV는 Git LFS로 받는다. [GitHub Git LFS 안내](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-git-large-file-storage)

- **One Wheel** — MATLAB/Simulink R2026a에서 `MATLAB-Simulink/01-One-Wheel/simulink`를 현재 폴더로 열고 `run_brake_project`를 실행한다. `verify_brake_project`는 추가 검산을 수행한다.
- **최종 제출 모델** — `MATLAB-Simulink/03-Submission`에서 `CAE_Brake_ABS_system.slx`를 열고 **Run**을 누른다. 기본값은 μ=0.9다. 저마찰 제출 모델을 실행할 때는 MATLAB에서 `BC_CASE = struct('road_mu', 0.2);`를 설정한다. 버전을 바꿔 열 때는 앞서 연 모델을 닫고 해당 폴더로 이동한다.
- **발표 수치 재현** — `MATLAB-Simulink/04-Study-60kmh`에서 `run_all_cases`를 실행한다. μ=0.9, 0.2를 한 번씩 실행하며 A/B 총 네 케이스를 `results/strong_brake_<시각>/`에 새로 기록한다. 저장소에 포함된 과거 실행의 원시 CSV와 바퀴별 COMSOL 연계 자료도 같은 구조다.
- **COMSOL** — COMSOL Multiphysics 6.4에서 [μ=0.9](COMSOL/mu_09) 또는 [μ=0.2](COMSOL/mu_02)의 System A/B 모델을 연다. **Results → 3D temperature**에서 온도 분포를, **Tables → Test2 thermal history**에서 시간 이력을 확인한다. 3D 재계산과 입력 전처리 방법은 상세 문서에 있다. [COMSOL 실행 안내](COMSOL/README.md)

## 팀 BrakeThru

| 팀원 | 역할 |
| --- | --- |
| **김차니** · 팀장 | MATLAB/Simulink 차량 동역학과 제동 시스템 모델링, 회생·마찰 협조제어, 시뮬레이션 성능 비교 |
| **나태우** · 팀원 | COMSOL 디스크·패드 모델과 열응답·상대 마모 분석, CarMaker 차량 모델 파라미터 추출 및 주행 시각화 |

## 참고 문헌

- Zhang, Zhou & Zhao (2020), 휠·차체 동역학, 타이어 힘, 제동 슬립 관계. [논문](https://doi.org/10.1177/1687814020925222)
- Park, Choi & Hyun (2016), EMB의 모터·스크루·패드 압착력 관계. [논문](https://doi.org/10.7467/KSAE.2016.24.3.365)
- Li et al. (2022), 회생모터와 마찰 액추에이터의 응답을 고려한 제동토크 배분. [논문](https://doi.org/10.1049/itr2.12177)
- Choi (2008), 연속 휠 슬립 제어. [논문](https://doi.org/10.1109/TCST.2007.916308)
- Zhou et al. (2025), Burckhardt 건조 아스팔트 계수. [논문](https://doi.org/10.3390/wevj16030156)
- MathWorks, 유압·피스톤 압착과 디스크 마찰토크 관계. [Disc Brake](https://www.mathworks.com/help/sdl/ref/discbrake.html)
