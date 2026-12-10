# Simulink One Wheel Modeling Analysis

[프로젝트 README](README.md) · [출처와 적용 범위](Reference.md)

4륜으로 확장하기 전에 한 개 바퀴에서 **제동토크가 슬립과 감속을 어떻게 바꾸는지**, 그리고 **회생토크가 빠졌을 때 마찰제동이 얼마나 잘 보충하는지**를 확인했다. ¼차량, 구동계의 회생제동, EMB, 두 종류의 ABS를 한 폐루프로 연결했다. 이 단계의 A–D는 초기 EMB 모델의 제어 조합이다. Full Car부터 유압식·룰 기반 조합을 System A, EMB·연속 슬립 PI 조합을 System B로 부른다. [단일 바퀴 SLX](MATLAB-Simulink/01-One-Wheel/CAE_SingleWheelBrake.slx) · [모델 파라미터](MATLAB-Simulink/01-One-Wheel/brake_parameters.m)

## 1. 폐루프 구성

`TestInputs → DecelReference → SlipABS → BrakeCoordinator` 순서로 운전자 요구를 처리한다. Coordinator는 허용토크를 `RegenDrive`와 `EMBController → EMBPlant`에 보낸다. 두 경로의 실제 토크로 차체와 휠을 감속시키고, `TireRoad`의 슬립률과 실제 액추에이터 상태를 다시 제어기에 전달한다. 제어 주기는 1 ms, 연속 상태 적분 간격은 0.1 ms다. 제어기는 Unit Delay를 통해 직전 제어 주기의 측정값을 읽는다.

<div align="center">

| 입력·상태 | 초기 모델 값 | 의미 |
| --- | ---: | --- |
| 등가 질량 $m_q$ | 450 kg | 바퀴 하나가 담당하는 차체 질량 |
| 휠 관성 $J_w$ | 1.4 kg·m² | 회전운동 응답 |
| 유효 구름반경 $r_w$ | 0.32 m | 휠 각속도와 원주속도 환산 |
| 수직하중 $F_z$ | $m_qg$ | 평지 직진, 초기 모델에서는 일정 |
| 슬립 계산 속도 하한 $v_\varepsilon$ | 0.5 m/s | 저속 분모 보호 |
| ABS 종료 속도 | 1.5 m/s | 차속이 기준 이하이면 요구토크 그대로 통과 |

</div>

<p align="center"><a href="presentation/figures/wheel-dynamics.png"><img src="presentation/figures/wheel-dynamics.png" width="490" alt="One Wheel에서 휠 가속도와 각속도를 계산하는 블록"></a></p>

### 처음 열었을 때 따라가는 순서

One Wheel에서는 차체와 휠의 속도가 각각 따로 계산된다. 두 속도의 차이가 타이어가 노면에서 얼마나 미끄러지는지를 알려 주고, 그 값으로 ABS가 쓸 수 있는 토크를 다시 정한다. 아래 표를 위에서 아래로 읽으면 다음 제어 주기에 어떤 값이 되먹임되는지 따라갈 수 있다.

<div align="center">

| 순서 | 모델에서 확인할 값 | 다음 계산에 쓰이는 방식 |
| :--- | :--- | :--- |
| 1. 운전자 요구 | `TestInputs`의 요구 감속도·노면·충전 한도 | `DecelReference`가 목표 감속도와 휠 기준 요구토크를 만든다. |
| 2. 타이어 상태 | 차속 $v$와 휠 원주속도 $r_w\omega$ | `TireRoad`가 슬립률과 노면에서 전달되는 타이어 힘을 계산한다. |
| 3. 제동 허용량 | `SlipABS`의 허용토크 | 회생과 마찰이 함께 쓸 수 있는 바퀴별 토크 상한이 된다. |
| 4. 액추에이터 응답 | 실제 회생토크 $T_r$, 실제 마찰토크 $T_f$ | 바퀴 각속도와 차량 속도를 갱신하고 에너지·정지거리 계산에 쓰인다. |

</div>

## 2. 차량·바퀴 운동식과 타이어

제동 중 타이어 종력 $F_x$를 양의 크기로 놓으면 차체에는 감속 방향, 회전하는 휠에는 굴림 방향으로 작용한다. 회생토크 $T_r$와 EMB 마찰토크 $T_f$는 휠 회전을 줄이는 방향으로 작용한다.

$$
m_q\dot v=-F_x,\qquad
J_w\dot\omega=r_wF_x-T_r-T_f,\qquad
\lambda=\frac{v-r_w\omega}{\max(v,v_\varepsilon)}.
$$

회전 평형식에서 각가속도를 구해 적분하고, $v$와 $r_w\omega$의 차를 슬립률로 만들었다. 슬립이 0이면 순수 구름이다. 타이어를 굴리는 토크보다 제동토크가 지속해서 크면 $r_w\omega$가 차속보다 빠르게 감소하고 슬립이 커진다.

마찰은 Burckhardt의 $f(s)=c_1(1-\exp(-c_2s))-c_3s$를 쓴다. $(c_1,c_2,c_3)=(1.2801,23.99,0.52)$일 때 피크 슬립은 $\lambda_p=\ln(c_1c_2/c_3)/c_2\approx0.17$이다. 코드에서는 $f$를 피크에서 1이 되도록 나누고 음의 슬립에도 부호를 확장한다. 실제 타이어 종력은 $F_z$와 노면별 피크 계수 $\mu_\mathrm{road}$를 곱해 얻는다. 피크를 넘은 뒤에는 슬립을 더 키워도 제동력이 떨어질 수 있어 시험 ABS 목표를 0.12로 뒀다. [타이어 계수 출처](Reference.md#paper-zhou) [차량·휠 운동 참고 문헌](Reference.md#paper-zhang)

감속 요구 $d_\mathrm{ref}$를 휠 쪽 토크로 바꿀 때는 작은 슬립에서 $r_w\dot\omega\approx\dot v$를 사용해 병진 질량과 회전관성을 함께 반영했다.

$$
T_\mathrm{req}=(m_q r_w+J_w/r_w)d_\mathrm{ref}.
$$

**요구토크를 숫자로 확인하기.** 초기 모델에서 $m_q=450$ kg, $r_w=0.32$ m, $J_w=1.4$ kg·m²다. 목표 감속도가 1.8 m/s²일 때 $(450\times0.32+1.4/0.32)\times1.8\approx267.1$ N·m를 한 바퀴에 요구한다. 이 값에 실제 토크가 즉시 도달하는지는 모터·EMB의 응답과 접지 한도에 달려 있다. 따라서 목표 감속, 허용토크, 실제 감속을 서로 다른 신호로 본다.

일상 감속에서는 `DecelReference`가 시간상수 0.08 s의 추종과 목표 저크 한도 4 m/s³를 적용할 수 있다. 급제동은 시험에서 지정한 감속 요구 램프로 시작한다.

## 3. 구동계 회생, EMB와 ABS

### 회생 모터와 보상

회생모터는 시정수 0.025 s의 1차 토크 응답을 사용했다. 회생 상한은 바퀴측 650 N·m, 충전전력 한도, 저속 페이드, SOC 상한으로 결정된다. 5.0 m/s에서 1.5 m/s로 바퀴 원주속도가 떨어지면 저속 허용계수는 1에서 0으로 감소한다. 실제 회생전력 $T_r\omega$에 효율 0.90을 곱하고 시간 적분해 gross 회수량을 계산했다. 초기 모델에는 EMB의 구리손과 기계출력에 따른 전기 소비의 근사치도 있어 net 회수량을 확인할 수 있다.

기본 배분은 $T_r^\mathrm{cmd}=\min(B,T_{r,\max})$, $T_f^\mathrm{cmd}=B-T_r^\mathrm{cmd}$이며 $B$는 ABS 이후의 토크 예산이다. 개선 모드는 ABS가 개입하지 않을 때 현재 차속에서 $0.12$ s 뒤의 속도 $v-0.12d_\mathrm{ref}$를 예측해 마찰제동을 앞당긴다. 직전 제어 주기의 실제 EMB 토크를 보고 회생 명령을 조정해 중첩을 줄인다. ABS가 토크를 크게 풀 때는 두 채널의 증가를 함께 억제한다.

### EMB 압착력

EMB는 토크 목표를 한 면의 압착력 목표로 환산한다. 모터 전류가 만드는 토크 $K_tI$에서 스크루 반력의 환산 토크와 모터 마찰을 빼 모터 회전을 구한다. 모터 각도 $\theta_m$에서 감속비 $N=20$, 스크루 리드 $l=2$ mm를 적용하면 $x=l\theta_m/(2\pi N)$만큼 이동한다. 간극 0.25 mm를 지난 뒤의 압축변위를 $\delta=\max(0,x-\mathrm{gap})$로 놓고 $F_c=k_1\delta+k_2\delta^2$의 101점 조회표로 압착력을 계산했다.

앞서 구한 한 면 압착력과 패드 마찰계수 0.38, 유효 마찰반경 0.125 m를 사용한다. 바퀴당 토크 $T_f=2\mu_pr_\mathrm{eff}F_c$의 인자 2는 로터 양쪽의 패드 마찰을 합한 값이다. $F_c=16{,}000$ N이면 1,520 N·m다. 개선 배분에서는 마찰제동이 필요할 때 바로 접촉할 수 있도록 패드를 간극 안에서 대기시키는 경로도 포함했다. [압착력 모델 참고 문헌](Reference.md#paper-park)

<p align="center"><a href="presentation/figures/emb-simulink.png"><img src="presentation/figures/emb-simulink.png" width="490" alt="EMB의 Clamp Servo, Electric Motor, Screw and Contact 블록"></a></p>

### ABS 토크 제한

- **룰 기반**은 활성화 후 $\lambda<0.10$이면 3,500 N·m/s로 증가, $\lambda>0.14$이면 16,000 N·m/s로 감소시킨다. 그 사이에서는 이전 토크를 유지한다.
- **연속 슬립 PI**는 $e_k=0.12-\lambda_k$로 두고 $B_k=B_{k-1}+K_p(e_k-e_{k-1})+K_iT_s e_k$로 갱신한다. $T_s=0.001$ s, $K_p=2200$, $K_i=6500$이다.
- **공통 처리**로 슬립이 처음 목표를 넘기기 전에는 요구토크를 전달하고, ABS 개입 중 두 출력은 0과 운전자 요구토크 사이로 제한한다. 조정은 연속값의 토크 명령을 디지털 제어주기마다 갱신하는 방식이다.

## 4. 초기 시험과 결과

<div align="center">

| 시험 | 입력 | 확인할 것 |
| --- | --- | --- |
| 가속페달 해제 | 50 km/h, 0.5 s부터 목표 감속 1.8 m/s² | 감속 기준 성형에 따른 초기 저크와 회수량 |
| 회생 한도 급감 | 60 km/h, 목표 2.0 m/s², 2 s에 충전 한도 20 → 2.5 kW | 실제 회생이 감소할 때 마찰토크 보상 |
| 균일 저마찰 급제동 | 80 km/h, μ=0.28, 목표 6 m/s²까지 0.15 s 램프 | ABS 목표 슬립과 차체 감속 변동 |
| 마른 노면 → 저마찰 | 80 km/h에서 급제동 중 2 s에 μ=0.9 → 0.28 | 접지가 갑자기 줄었을 때의 휠 슬립과 잠김 |

</div>

초기 비교에서 A/C는 기본 배분, B/D는 개선 배분이다. A/B에는 룰 기반 ABS, C/D에는 PI ABS를 사용했다.

- 가속페달 해제 시험에서 기준 성형을 켰을 때 피크 저크가 46.30 → 4.00 m/s³, RMS가 3.03 → 1.08 m/s³로 줄었다. gross 회수량은 10.80 → 10.75 Wh였다. 이 시험에서 정지거리는 55.58 → 58.05 m였다.
- 회생 한도 급감에서 개선 배분(A → B)은 토크 부족 적분을 32.48 → 19.19 N·m·s로 줄였다. 전체 RMS 저크는 4.03 → 4.17 m/s³였으며, 부족 토크와 전체 저크의 개선이 항상 함께 나타나지는 않았다.
- 균일 저마찰에서 기본 배분끼리 비교(A → C)하면 슬립 RMSE가 0.07898 → 0.03452, 전체 RMS 저크가 24.58 → 4.50 m/s³였다. 이 시험의 제어 차이를 확인한 뒤 Full Car의 액추에이터와 저속 구간에서 다시 비교했다.

[초기 시험 CSV](results/One-Wheel/metrics.csv) · [시간 간격과 노면전환 검산](results/One-Wheel/validation.csv)

### 그래프에서 어떤 곡선을 비교했나

저마찰 그래프의 A/B는 룰 기반, C/D는 연속 슬립 PI다. **A와 C**는 기본 토크 배분을 동일하게 두고 ABS의 영향을 보고, **B와 D**는 개선 배분을 동일하게 두고 ABS의 영향을 본다. 반대로 **A와 B**, **C와 D**는 각 ABS 안에서 토크 배분의 차이를 본다. 표에 적은 저크 RMS는 일정 구간에서의 변동 크기를 요약한 값이고, 최고 저크는 제동 중 짧은 충격에도 크게 반응한다. 회생 한도 급감 시험처럼 토크 부족 적분이 줄어도 전체 RMS 저크는 같은 방향으로 바뀌지 않을 수 있어 두 지표를 함께 봤다.

<p align="center"><a href="presentation/figures/one-wheel-low-friction.png"><img src="presentation/figures/one-wheel-low-friction.png" width="530" alt="초기 균일 저마찰 ABS A–D 결과"></a></p>

## 5. 실행

MATLAB/Simulink R2026a에서 `MATLAB-Simulink/01-One-Wheel`로 이동한다. `CAE_SingleWheelBrake.slx`를 열고 **Run**하면 모델 작업공간에 저장된 값으로 실행된다. 각 시험의 입력과 모델 가정은 [brake_parameters.m](MATLAB-Simulink/01-One-Wheel/brake_parameters.m)에서 확인할 수 있다. 저장된 모델을 바꾸지 않고 저마찰 PI 시험을 다시 설정하려면 MATLAB 명령창에서 아래처럼 모델 작업공간에 파라미터를 적용한 후 실행한다.

```matlab
mdl = 'CAE_SingleWheelBrake';
load_system(mdl)
p = brake_parameters();
p.scenario = 3;
p.v0 = 80/3.6;
p.abs_mode = 2;
ws = get_param(mdl, 'ModelWorkspace');
names = fieldnames(p);
for k = 1:numel(names)
    assignin(ws, names{k}, p.(names{k}));
end
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
log = out.get('BrakeLog');
```

`BrakeLog`의 시간과 신호를 확인한 뒤 설정을 저장할 필요가 없으면 `close_system(mdl, 0)`으로 닫는다. 최종 4륜에서는 전후 하중이동과 후륜 단일 모터를 여기의 폐루프에 추가했다. [Full Car Modeling Analysis](Simulink_02_Full_Car_Analysis.md)
