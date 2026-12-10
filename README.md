# BrakeThru | 전기차 회생·마찰 협조제동

**2026 Fall CAE 교과목 최종 프로젝트 · 미래자동차공학과**

[최종 발표자료 PowerPoint](presentation/CAE%20Final%20Project_fin.pptx) · [파일 트리와 실행 방법](#files)

그림을 클릭하면 원본을 크게 볼 수 있다. CarMaker 미리보기는 해당 영상으로 연결된다.

## 목차

<div align="center">

| | |
| --- | --- |
| [01. Introduction · 프로젝트 개요](#introduction) | [07. Simulink Modeling · Full Car](#full-car) |
| [02. Team · 팀 소개와 역할](#team) | [08. Regenerative Motor & Battery · 회생과 Simulink 결과](#motor-battery) |
| [03. Topic & Background · 주제와 배경지식](#topic-background) | [09. COMSOL · 디스크·패드 FEM과 상대 마모](#comsol) |
| [04. Project Architecture · 해석 흐름](#architecture) | [10. CarMaker Visualization · 주행 리플레이](#carmaker) |
| [05. Parameter Extraction · 기준 차량과 파라미터](#parameters) | [11. Conclusion · 결과와 설계 선택](#conclusion) |
| [06. Simulink Modeling · One Wheel](#one-wheel) | [12. Reference · 참고 자료](#references) |

</div>

<a name="introduction"></a>

## 01. Introduction · 프로젝트 개요

전기차가 감속하면 구동모터가 회생제동을 맡을 수 있다. 정차에 가까워지면 회생에 맡길 수 있는 토크가 줄어들고, 줄어든 만큼 마찰 브레이크가 이어받아야 한다. 두 토크의 합이 순간적으로 달라지면 가속도가 변해 운전자와 탑승자가 꿀렁임을 느낀다. 눈길처럼 접지력이 낮은 노면에서는 바퀴가 잠기지 않도록 ABS도 제동토크를 조절한다.

우리 팀의 목표는 **회생 에너지를 활용하면서 저마찰 노면의 슬립과 저크를 줄이는 통합 제동 시스템**을 만드는 것이었다. 동일한 차량, 타이어, 회생계와 토크 배분 조건에 유압식·룰 기반 ABS와 EMB·연속 슬립 PI ABS를 각각 붙여 어떤 응답 차이가 생기는지 확인했다.

<a name="team"></a>

## 02. Team · 팀 소개와 역할

**BrakeThru**는 ‘한계를 돌파하다’라는 **Break Through**에 자동차의 **Brake System**을 겹쳐 지은 이름이다. 기존 제동 시스템의 한계를 살펴보고, 거기서 생기는 승차감과 제동 안정성 문제를 새로운 제어 조합으로 개선하자는 뜻을 담았다.

<p align="center"><a href="presentation/figures/brakethru-brake.png"><img src="presentation/figures/brakethru-brake.png" width="330" alt="BrakeThru 팀명 소개 슬라이드의 브레이크 디스크와 금색 캘리퍼"></a></p>

### 공동 설계

**김차니·나태우**는 전기차 제동을 프로젝트 주제로 정한 뒤, **회생제동–EMB–연속 슬립 제어**를 함께 스터디했다. 회생토크가 저속에서 줄어드는 구간과 저마찰에서 ABS가 개입하는 구간을 구분하고, 공통 회생·마찰 협조제어 아래에서 두 액추에이터·ABS 조합을 비교하는 구조를 함께 설계했다. 기준 차량의 입력과 비교 시나리오를 정하고, 차량에서 계산한 제동 하중을 부품 열해석으로 넘기는 방법과 최종 성능 평가를 함께 논의했다.

### 담당 모델과 해석

<div align="center">

| 팀원 | 담당 | 모델링과 분석 기여 |
| :--- | :--- | :--- |
| **김차니** · 팀장 | MATLAB / Simulink | One Wheel에서 Full Car로 차량 동역학을 확장하고, 유압과 EMB 액추에이터, 휠별 ABS, 회생·마찰 협조제어를 Simulink에 구현했다. 바퀴별 토크·속도·압착력의 출력과 정지거리·저크·회수량 평가를 담당했다. |
| **나태우** · 팀원 | COMSOL Multiphysics / CarMaker | CarMaker 데모 차량에서 질량·좌표·관성·구동계 입력을 추출해 전차량 파라미터의 근거를 마련했다. Simulink의 휠 출력이 접촉 발열로 이어지도록 디스크·패드 FEM을 구성하고, 1D 약형 검산, 3D 열경계와 메시 설정, 열수지 및 상대 마모 분석을 진행했다. 제동 응답을 CarMaker에서 재생해 두 조합의 거동을 시각화했다. |

</div>

차량 파라미터는 CarMaker에서 Simulink로, 실제 휠 제동 하중은 Simulink에서 COMSOL로 이어졌다. 이 연결을 바탕으로 팀은 슬립·저크·회수량과 디스크·패드의 온도 및 상대 마모를 함께 비교했다.

<a name="topic-background"></a>

## 03. Topic & Background · 주제와 배경지식

<p align="center"><a href="presentation/figures/braking-ride-comfort.png"><img src="presentation/figures/braking-ride-comfort.png" width="350" alt="전기차 택시 감속 시 꿀렁임을 표현한 발표자료 삽화"></a></p>

제동할 때의 **감속도**는 속도가 얼마나 빠르게 줄어드는지 나타내고, **저크**는 그 감속이 얼마나 급하게 변하는지 나타낸다. $j_x=da_x/dt$이고 단위는 m/s³다. 같은 감속도로 멈추더라도 제동력이 갑자기 커지거나 반복해서 풀리면 저크가 커질 수 있다. 특히 두 경우를 나눠 살폈다.

- **회생과 마찰이 교대할 때** — 회생이 먼저 줄면 토크가 모자라고, 마찰이 너무 빠르게 더해지면 한동안 토크가 겹친다.
- **저마찰에서 ABS가 개입할 때** — 잠김을 막는 과정에서 토크가 반복해 바뀌므로, 목표 슬립을 추종하는 방식에 따라 감속의 흔들림이 달라질 수 있다.

### 회생제동은 어떻게 에너지를 되돌리나

가속 중에는 배터리의 전기에너지가 모터를 거쳐 바퀴로 간다. 감속 중에는 바퀴가 모터를 돌리고 모터는 발전기로 작동한다. 이때 운동을 저지하는 토크가 제동력의 일부가 되며, 휠 측에서 회수 가능한 기계출력은 회생토크와 각속도의 곱인 $T_r\omega$다. 실제 배터리에 들어가는 전력은 변환 효율과 배터리가 받는 충전전력에 따라 달라진다.

<div align="center">

| 주행 단계 | 바퀴에서 일어나는 일 |
| --- | --- |
| 가속 페달을 밟음 | 배터리 → 모터 → 바퀴 순으로 에너지를 전달한다. |
| 가속 페달에서 발을 뗌 | 허용 범위에서 바퀴 → 모터 → 배터리로 에너지를 회수하며 감속한다. |
| 브레이크를 밟음 | 회생토크와 마찰토크를 합쳐 제동 요구에 대응한다. 회생은 타이어 접지와 배터리 충전 한도의 영향을 받는다. |
| 저속에서 정차 | 휠 원주속도가 떨어지면 회생 허용량을 줄이고 마찰제동이 이어받는다. |

</div>

저속에서 역기전력이 작아지는 효과는 프로젝트의 **5.0~1.5 m/s 회생 페이드**로 표현했다. 또 배터리 SOC가 상한에 가까워지면 충전에 할당하는 전력이 낮아지도록 설정했다. 실제 토크는 저속 허용량, 배터리 전력, ABS 한도가 함께 정한다. [MathWorks 회생·마찰제동 예제](Reference.md#manual-regen)

### 유압식 브레이크와 EMB는 어떻게 패드를 누르나

<div align="center">

| 유압식 브레이크 · System A | 전자기계식 브레이크(EMB) · System B |
| --- | --- |
| <a href="presentation/figures/hydraulic-actuator.png"><img src="presentation/figures/hydraulic-actuator.png" width="225" alt="압력에 의해 피스톤이 패드를 누르는 유압식 작동도"></a> | <a href="presentation/figures/emb-actuator.png"><img src="presentation/figures/emb-actuator.png" width="225" alt="모터와 감속기, 스크루가 패드를 누르는 EMB 작동도"></a> |
| 압력이 전달되면 피스톤이 직선으로 이동한다. 패드가 로터에 닿은 뒤 압력 $p$와 피스톤 면적 $A_p$에 비례해 한쪽 압착력 $F_c=pA_p$를 만든다. | 전류를 받은 모터의 회전이 감속기와 스크루를 지나 직선변위로 바뀐다. 간극을 닫은 뒤 패드 압축량에 따라 $F_c$가 커진다. |

</div>

두 방식은 압착력을 만드는 경로가 다르고, 패드–디스크의 마찰로 토크를 만드는 관계는 같다. 양면을 모델링했으므로 $T_f=2\mu_p r_\mathrm{eff} F_c$다. 모델에서 $\mu_p=0.38$, $r_\mathrm{eff}=0.125$ m, 최대압착력 16 kN을 공통 적용해 각 바퀴의 최대 마찰토크를 1,520 N·m로 맞췄다. 유압 압력의 전달 지연과 EMB 모터·기구의 응답은 각각의 모델에 반영했다. [MathWorks 디스크 브레이크](Reference.md#manual-disc-brake) · [EMB 압착력 모델 참고 문헌](Reference.md#paper-park)

### ABS는 무엇을 보고 제동토크를 바꾸나

차량이 움직이는 속도는 $v$, 휠이 구르는 속도는 $r_w\omega$다. 제동하면 휠이 차체보다 먼저 느려지고 두 속도의 차이가 **제동 슬립률** $\lambda$로 나타난다.

$$
\lambda=\frac{v-r_w\omega}{\max(v,\varepsilon)}
$$

예를 들어 차속이 10 m/s일 때 휠 원주속도가 8.8 m/s이면 슬립률은 0.12다. 순수 구름에서는 0이며, 차체가 움직이는 동안 휠이 멈추면 저속 수치 보호 구간 바깥에서 1에 해당한다. 저속에서는 $\varepsilon$으로 분모가 너무 작아지는 것을 막는다. [MathWorks 단일 휠 ABS 예제](Reference.md#manual-abs)

<p align="center"><a href="presentation/figures/wheel-slip.png"><img src="presentation/figures/wheel-slip.png" width="320" alt="휠의 각속도, 전진 속도, 접지점을 표시한 슬립 개념도"></a></p>

슬립이 조금 생기면 타이어 종력이 커지지만 마찰곡선의 정점을 지나면 제동토크를 더 줘도 접지력을 잃을 수 있다. 우리 Burckhardt 타이어 모델의 정점은 약 0.17이며 ABS 목표는 0.12다. 그림은 프로젝트의 계수로 계산했다. [타이어 계수 출처](Reference.md#paper-zhou) 같은 슬립률에서 저마찰 노면의 타이어가 전달할 수 있는 힘은 더 작다. 이때 노면–타이어 계수 $\mu_\mathrm{road}$와 위에서 사용한 패드–디스크 계수 $\mu_p$는 서로 다른 접촉면의 값이다.

<p align="center"><a href="presentation/figures/tire-friction-slip.png"><img src="presentation/figures/tire-friction-slip.png" width="475" alt="프로젝트 Burckhardt 모델에서 고마찰과 저마찰의 슬립–마찰 곡선, 그리고 ABS 유지 구간"></a></p>

<div align="center">

| 구분 | 슬립을 보고 하는 일 |
| --- | --- |
| **룰 기반 ABS · A** | 0.10 미만에서 허용토크를 올리고, 0.10~0.14에서 유지하고, 0.14를 넘으면 내린다. 증가율과 감소율은 각각 3,500, 16,000 N·m/s의 크기로 설정했다. |
| **연속 슬립 PI ABS · B** | 1 ms마다 목표 0.12와 실제 슬립의 차를 계산한다. 오차와 직전 오차의 변화로 허용토크의 증분을 구한다. 같은 제어 주기에서 룰 기반보다 세분된 토크 명령을 낼 수 있다. |

</div>

두 제어기의 출력은 바퀴별 운전자 요구토크 이내로 제한했다. PI의 가변 토크 명령을 실제 압착력으로 전달하는 액추에이터로 모터·스크루형 EMB를 택했다. 여기서 **연속 슬립 제어**는 디지털 제어주기마다 연속값의 토크 명령을 갱신하는 방식을 뜻한다. [Pretagostini 외, 휠 슬립 제어와 액추에이터](Reference.md#paper-pretagostini)

<a name="architecture"></a>

## 04. Project Architecture · 해석 흐름

<div align="center">

```mermaid
flowchart LR
    V["CarMaker 기준 차량<br/>질량·형상·구동계"] --> S["MATLAB / Simulink<br/>One Wheel → Full Car"]
    S --> A["A/B 비교<br/>차속·슬립·저크·회수량"]
    S --> C["COMSOL<br/>휠 토크·각속도 → 디스크·패드 열해석"]
    S --> R["CarMaker 리플레이<br/>종방향 위치 → A/B 주행 장면"]
```

</div>

첫 단계에서 차체·구동계의 입력을 정하고, Simulink에서 차의 종방향 거동과 실제 제동토크를 계산했다. 제동 성능과 회수량을 비교한 뒤, 같은 주행의 앞왼쪽 휠(FL) 하중을 COMSOL로 넘겨 부품의 온도를 비교했다. 마지막으로 두 차량의 감속과 정차 위치를 CarMaker에서 재생했다. 각 도구 사이에는 차량 파라미터나 시간 이력을 파일로 주고받았다.

<a name="parameters"></a>

## 05. Parameter Extraction · 기준 차량과 파라미터

기준 차량으로 CarMaker Basic Library의 **Tesla Model Y RWD 데모**(`Demo_Tesla_Y_Custom`)를 택했다. 전기차 제동 승차감에 관한 후기가 주제 선정의 계기였다. 차량을 후륜구동으로 잡으면 감속할 때 후륜의 수직하중이 감소하는 상황에서, 후륜 단일 모터가 얼마만큼 회생을 맡을 수 있는지 살피기 좋았다.

<p align="center"><a href="presentation/figures/tesla-model-y-rwd.jpg"><img src="presentation/figures/tesla-model-y-rwd.jpg" width="445" alt="흰색 Tesla Model Y 후륜구동 차량 사진"></a></p>

<p align="center"><em>2024 Tesla Model Y RWD · LuvsMG481 · CC BY-SA 4.0. <a href="Reference.md#visual-tesla">사진 출처</a></em></p>

<div align="center">

| 항목 | 이유와 적용 |
| --- | --- |
| 질량 **1,995.044 kg** | 초기 4륜 모델의 1,800 kg 가정에서, 데모 차체 1,741.9 kg과 휠·캐리어 질량을 합산한 값으로 변경했다. |
| 축거 **2.890 m**, 무게중심 높이 **0.629792 m** | 앞뒤 휠의 좌표 차로 축거를 구했다. 부품 위치를 질량으로 가중평균해 무게중심을 구했다. 감속 시 앞뒤 하중이 나뉘는 정도를 결정하는 입력이다. |
| 휠 관성 **2.3315 kg·m²/휠** | 전륜 2.392, 후륜 2.271 kg·m²의 회전축 관성을 네 바퀴에서 평균했다. |
| 후륜 모터 **1개**, 감속비 **9.1** | 데모의 RWD 구성과 감속비를 반영했다. 모터 토크는 후륜 두 바퀴가 나눈다. |
| 유효 구름반경 **0.320 m**, 회생 상한 **650 N·m/후륜**, 배터리 **21 kWh** | 구름반경은 초기 모델 값을 유지했다. 회생 상한과 등가 배터리 용량은 제동 모델의 비교 조건으로 설정했다. |

</div>

<p align="center"><a href="presentation/figures/carmaker-model-y.png"><img src="presentation/figures/carmaker-model-y.png" width="425" alt="CarMaker에서 선택한 Tesla Model Y 데모 차량과 시험 화면"></a></p>

데모에서 읽은 값, 부품치를 합산해 유도한 값, 시험을 위해 가정한 값을 구분해 기록했다. Excel에는 차량 파일의 원본 키와 줄 번호가 있어 어느 항목을 읽었는지 따라갈 수 있다. [차량 파라미터 Excel](CarMaker/Demo_Tesla_Y_Custom_Parameters.xlsx) · [CarMaker 차량 파라미터 분석](Vehicle_CarMaker_Analysis.md)

<a name="one-wheel"></a>

## 06. Simulink Modeling · One Wheel

처음에는 차체 질량 450 kg에 해당하는 한 바퀴만 모델링했다. 타이어 힘 $F_x$는 차체를 감속시키는 동시에 휠을 굴리는 쪽으로 $r_wF_x$의 토크를 가한다. 휠은 이 토크에서 회생과 마찰제동 토크를 뺀 만큼 느려진다. 휠 속도와 차속으로 슬립을 다시 구해 타이어 힘과 ABS를 갱신하는 폐루프다.

<p align="center"><a href="presentation/figures/wheel-dynamics.png"><img src="presentation/figures/wheel-dynamics.png" width="490" alt="One Wheel Simulink에서 휠 토크 평형과 속도 적분을 연결한 블록"></a></p>

먼저 회생 한도가 갑자기 줄어드는 경우와 저마찰 급제동을 만들어, **마찰토크로 얼마나 빨리 보상하는지**와 **슬립을 얼마나 잘 잡는지**를 따로 봤다. 초기 균일 저마찰 시험에서 기본 토크 배분을 공유한 조합끼리 비교했을 때, PI 방식의 슬립 RMSE는 0.07898에서 0.03452로 낮아졌다. 여기의 A–D는 초기 EMB 모델의 제어 조합 이름이다. 4륜으로 확장한 뒤 유압·룰 기반과 EMB·PI를 System A/B로 비교했다. [One Wheel 모델링과 시험 분석](Simulink_01_One_Wheel_Analysis.md)

<a name="full-car"></a>

## 07. Simulink Modeling · Full Car

휠 모델을 FL·FR·RL·RR로 확장했다. 타이어 힘 네 개를 더해 차체를 감속시키고, 감속할 때 전륜으로 이동하는 하중을 $\Delta F_z=-ma_xh/L$로 계산했다. 후륜 수직하중이 줄면 회생에 쓸 수 있는 후륜 접지 한도도 작아진다. 이 피드백이 ¼차량에서 4륜 모델로 넘어가면서 추가한 중요한 물리 효과다.

<div align="center">

| 최종 전차량 모델 | 감속 시 전후 하중이동 |
| --- | --- |
| <a href="presentation/figures/full-car-simulink.png"><img src="presentation/figures/full-car-simulink.png" width="245" alt="A/B 전차량 Simulink 모델 구조"></a> | <a href="presentation/figures/longitudinal-load-transfer.png"><img src="presentation/figures/longitudinal-load-transfer.png" width="245" alt="감속하면 전륜 수직하중이 늘고 후륜은 줄어드는 모멘트 개념도"></a> |

</div>

### Common Brake Blending

1. **앞뒤 토크 배분.** 감속 요구에서 바퀴 회전관성을 포함한 총 요구토크를 구한다. 후륜에 회생 정격과 접지 한도 내의 토크를 먼저 배분하고, 나머지는 전륜에 맡긴다. ABS가 각 바퀴의 총 제동 허용토크를 정한다.
2. **저속에서 회생을 마찰로 전환.** 후륜 원주속도가 5.0에서 1.5 m/s로 줄어들면 저속 회생 허용계수를 1에서 0으로 내린다. 감속도를 이용해 0.18초 뒤 차속을 예측하고, 그때 빠질 회생토크를 마찰제동이 미리 맡을 수 있게 한다.
3. **응답 지연과 토크 중첩 보상.** 마찰토크 명령이 증가할 때 2차 필터로 완만하게 올린다. 반대로 실제 마찰토크가 곧 늘어날 만큼 회생 명령을 미리 내린다. 두 방식에 같은 알고리즘을 적용해 A/B를 비교했다.

<p align="center"><a href="presentation/figures/torque-allocation-simulink.png"><img src="presentation/figures/torque-allocation-simulink.png" width="475" alt="Simulink에서 후륜 한도와 전륜 잔여 토크를 계산하고 네 바퀴에 배분하는 블록"></a></p>

[Full Car 모델링과 제어식](Simulink_02_Full_Car_Analysis.md) · [최종 제출용 SLX](MATLAB-Simulink/02-Full-Car/CAE_Brake_ABS_system.slx) · [MATLAB 파라미터](MATLAB-Simulink/02-Full-Car/brake_compare_parameters.m)

<a name="motor-battery"></a>

## 08. Regenerative Motor & Battery · 회생과 Simulink 결과

좌우 후륜은 하나의 모터를 공유한다. 그래서 두 바퀴의 회생 요청 중 작은 쪽을 공통 기준으로 잡고 축 토크로 환산했다. 모터가 명령을 따라오는 시간은 0.025 s의 1차 응답으로 표현했다. 회생 기계출력 $\sum_i T_{r,i}\omega_i$에 효율 0.90을 곱해 적분하면 배터리 측 회수량이 나온다. 비교 조건은 21 kWh 등가 팩, 초기 SOC 50%, 충전 상한 20 kW다. SOC 93~95%에서는 허용 충전전력을 점차 줄이는 모델을 뒀다.

<p align="center"><a href="presentation/figures/regenerative-energy.png"><img src="presentation/figures/regenerative-energy.png" width="385" alt="바퀴의 운동에너지가 발전기로 동작하는 모터를 거쳐 배터리로 돌아가는 그림"></a></p>

### Test 2 비교 결과

초기속도 **60 km/h**, 목표 감속도 **4.0 m/s²**로 고정하고 균일한 노면 μ=0.9와 0.2에서 각각 두 시스템을 달렸다. 아래 저크는 제동 입력부터 정차까지의 전체 RMS와, 느린 쪽 후륜의 원주속도가 5.0에서 1.5 m/s로 내려가는 구간의 RMS를 따로 계산한 것이다.

<div align="center">

| 지표 | 고마찰 A | 고마찰 B | 저마찰 A | 저마찰 B |
| --- | ---: | ---: | ---: | ---: |
| ABS 활성 슬립 RMSE | — | — | 0.07600 | 0.00991 |
| 전체 RMS 저크 (m/s³) | 2.12 | 2.15 | 4.95 | 1.05 |
| 저속 전환 RMS 저크 (m/s³) | 1.663 | 1.812 | 6.211 | 0.068 |
| 정지거리 (m) | 44.27 | 43.90 | 95.97 | 83.60 |
| 배터리 회수량 (Wh) | 20.07 | 19.86 | 33.26 | 28.59 |

</div>

<p align="center"><a href="presentation/figures/full-car-overall-mu02.png"><img src="presentation/figures/full-car-overall-mu02.png" width="550" alt="저마찰 노면에서 두 시스템의 차속·감속도·저크·슬립률·에너지 비교"></a></p>

고마찰에서는 두 시스템 모두 ABS가 개입하지 않았고 감속과 저크가 비슷했다. 저마찰에서는 B의 슬립 오차와 전체 저크가 작았고 정지거리가 **12.9%** 짧았다. B의 저속 전환 RMS 저크는 **98.9%** 낮았지만, 전체 최대 저크 10.90 m/s³는 전환이 끝난 뒤 나타났다. 두 구간을 구분해 평가한 이유다. [고마찰 전체 응답](presentation/figures/full-car-overall-mu09.png) · [저마찰 전환 확대](presentation/figures/full-car-blending-mu02.png) · [결과표 CSV](results/Full-Car/AB_metrics.csv)

<a name="comsol"></a>

## 09. COMSOL · 디스크·패드 FEM과 상대 마모

### 1D로 약형을 검산한 뒤 3D에 적용한 이유

먼저 뜨거운 쪽에 **1,000 W/m²**를 넣고 반대쪽을 **20 °C 외기**로 냉각하는 20 mm 평판을 풀었다. 직접 유도한 해석해의 가열면은 41.00 °C, 냉각면은 40.00 °C다. 지배방정식에 시험함수를 곱하고 전도항을 부분적분한 뒤, 가열면과 냉각면의 외향 법선을 구분해 자연경계항을 입력했다. 직접 입력한 Weak Form PDE와 내장 Heat Transfer의 가열면 온도가 모두 **41.00 °C**여서 열유속 부호와 대류 경계 입력을 확인했다. [1D 검산 모델](COMSOL/WeakForm_1D_Check.mph)

### 실제 제동 하중으로 디스크와 패드를 계산

전륜 좌우 이력이 일치하고 전륜이 전체 마찰 일의 96.4~98.4%를 담당해 FL을 대표로 골랐다. 페달 입력부터 첫 정차까지의 마찰토크와 휠 각속도에서 $P_f=|T_f\omega|$를 구했다. 로터의 축방향 절반과 패드 한 장을 모델링했으므로 접촉 경계에는 발열의 절반을 넣었다. 회전 로터에는 각속도 기반 이류를, 외기 노출면에는 대류와 선형화 복사를 적용했다.

<div align="center">

| 디스크·패드 3D 형상 | 표면을 두께 방향으로 스윕한 메시 |
| --- | --- |
| <a href="presentation/figures/comsol-rotor-pad-geometry.png"><img src="presentation/figures/comsol-rotor-pad-geometry.png" width="230" alt="COMSOL의 로터 반쪽과 패드 형상"></a> | <a href="presentation/figures/comsol-swept-mesh.png"><img src="presentation/figures/comsol-swept-mesh.png" width="230" alt="COMSOL 스윕 메시가 적용된 디스크와 패드"></a> |

</div>

Simulink 마찰 일과 COMSOL 누적 입열은 최대 0.10% 차이였고, 정차 시 열수지 잔차는 모두 0.001% 미만이었다. 저마찰에서 B는 A보다 디스크 최고온도가 **2.82 °C 낮았고**, 패드 최고온도는 **8.10 °C 높았다**. FL 누적 마찰 일은 65.35에서 72.92 kJ로 늘었다. 같은 재료를 가정해 Archard 방식으로 추정한 상대 마모는 B에서 **11.58% 증가**했다.

<div align="center">

| 저마찰 System A · 디스크 피크 52.93 °C | 저마찰 System B · 디스크 피크 50.10 °C |
| --- | --- |
| <a href="presentation/figures/comsol-temperature-a-mu02.png"><img src="presentation/figures/comsol-temperature-a-mu02.png" width="245" alt="System A의 앞왼쪽 디스크 피크 시점 온도 분포"></a> | <a href="presentation/figures/comsol-temperature-b-mu02.png"><img src="presentation/figures/comsol-temperature-b-mu02.png" width="245" alt="System B의 앞왼쪽 디스크 피크 시점 온도 분포"></a> |

</div>

[COMSOL FEM Analysis · 지배방정식, 약형 유도, 1D 검산, 3D FEM](Thermal_COMSOL_FEM_Analysis.md) · [열해석 결과표](results/COMSOL/Case_Summary.csv) · [저마찰 온도와 에너지 이력](presentation/figures/comsol-thermal-history-mu02.png)

<a name="carmaker"></a>

## 10. CarMaker Visualization · 주행 리플레이

Simulink에서 얻은 종방향 위치, 차속, 가속도를 0.01초 간격으로 보간해 TXT 파일로 내보냈다. CarMaker에서 A와 B의 위치 시계열을 각각 읽어, 두 차량이 감속하고 멈추는 모습을 같은 장면에서 비교했다. 영상은 **μ=0.9와 0.3**, 앞 절까지의 Simulink·COMSOL 저마찰 정량 시험은 **μ=0.2**다.

<div align="center">

| 고마찰 리플레이 · μ=0.9 | 저마찰 리플레이 · μ=0.3 |
| --- | --- |
| <a href="CarMaker/mu09_Visualization.mp4"><img src="presentation/figures/carmaker-mu09.png" width="235" alt="CarMaker 고마찰 A/B 제동 영상 미리보기"></a> | <a href="CarMaker/mu03_Visualization.mp4"><img src="presentation/figures/carmaker-mu03.png" width="235" alt="CarMaker 저마찰 A/B 제동 영상 미리보기"></a> |

</div>

[고마찰 영상](CarMaker/mu09_Visualization.mp4) · [저마찰 영상](CarMaker/mu03_Visualization.mp4) · [CarMaker 파라미터와 재생 방법](Vehicle_CarMaker_Analysis.md)

<a name="conclusion"></a>

## 11. Conclusion · 결과와 설계 선택

우리 팀은 **EMB + 연속 슬립 PI ABS + 회생·마찰 협조제동(System B)**을 선택했다. 저마찰에서 B는 목표 슬립을 더 잘 따라갔고, 전체 RMS 저크가 **78.7%** 낮았으며, 정지거리가 **95.97 m에서 83.60 m로** 줄었다. 그 조건에서 회수량은 **33.26 Wh에서 28.59 Wh로** 감소했고, 상대 마모 추정값은 높아졌다. 이 교환 관계에서 제동 안정성과 승차감을 먼저 두었다.

이 판단의 범위는 균일 노면의 직진 제동 시험이다. 액추에이터와 ABS를 함께 바꾼 조합의 결과이며, 저속 ABS 해제 직후의 토크 변동은 추가로 개선해 볼 부분이다. COMSOL에서는 예제 물성과 단순화한 형상을 공통으로 사용해 두 조합을 비교했다. 실제 재료·장치 물성, 반복 제동, 메시 수렴과 차량 시험의 대조가 남아 있다.

<a name="references"></a>

## 12. Reference · 참고 자료

논문에서 참고한 식, 소프트웨어 문서·블로그, 발표자료와 프로젝트 데이터, 사진과 그림의 출처를 [Reference.md](Reference.md)에 정리했다.

<a name="files"></a>

## 파일 트리와 실행 방법

```text
CAE-final-project/
├── README.md
├── Reference.md
├── Simulink_01_One_Wheel_Analysis.md
├── Simulink_02_Full_Car_Analysis.md
├── Thermal_COMSOL_FEM_Analysis.md
├── Vehicle_CarMaker_Analysis.md
├── MATLAB-Simulink/
│   ├── 01-One-Wheel/
│   │   ├── CAE_SingleWheelBrake.slx
│   │   └── brake_parameters.m
│   └── 02-Full-Car/
│       ├── CAE_Brake_ABS_system.slx
│       └── brake_compare_parameters.m
├── COMSOL/                  # 1D 검산과 μ=0.2·0.9 제출 모델 및 열하중 CSV
├── CarMaker/                # 차량 설정표와 A/B 영상 2개
├── results/                 # One Wheel, Full Car, COMSOL 핵심 검산·결과표
└── presentation/            # 최종 PowerPoint와 README에 삽입한 그림
```

- **MATLAB/Simulink R2026a** — 모델이 있는 폴더로 이동해 SLX를 열고 **Run**한다. Full Car의 기본값은 μ=0.9다. 저마찰은 실행 전 MATLAB 명령창에서 `BC_CASE = struct('road_mu', 0.2);`를 설정한다. [Full Car 실행과 신호 확인](Simulink_02_Full_Car_Analysis.md#4-실행과-로그-확인)
- **COMSOL Multiphysics 6.4** — `WeakForm_1D_Check.mph` 또는 노면별 A/B 모델을 연다. 3D 모델의 입력 CSV는 MPH에 내장되어 있으며, 외부 CSV도 같이 확인할 수 있다. [COMSOL 모델과 실행 순서](Thermal_COMSOL_FEM_Analysis.md#7-재현-순서와-결과-해석-범위)
- **대용량 모델 받기** — Git LFS를 설치한 뒤 최신 파일 트리를 내려받는다. 네 개의 3D MPH를 Git LFS로 받을 수 있다.

```bash
git lfs install
git clone --depth 1 https://github.com/Nataewoo/CAE-final-project.git
cd CAE-final-project
git lfs pull
```
