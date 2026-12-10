# COMSOL FEM Analysis — BrakeThru 디스크·패드 열해석

[프로젝트 README](README.md) · [출처와 적용 범위](Reference.md)

Simulink에서 얻은 실제 마찰토크와 휠 각속도를 브레이크 디스크–패드 접촉면의 열원으로 옮겼다. 계산은 두 단계로 진행했다. 먼저 해석해가 있는 **1D 평판의 정상 열전도**에서 지배방정식, 경계 열유속의 부호, 직접 입력한 약형을 검산했다. 이어서 같은 부호 규약을 적용한 **3D 비정상 열전달**에서 회전 디스크와 정지 패드의 온도를 비교하고, Simulink의 마찰 일과 COMSOL의 열수지를 대조했다.

[1D Weak Form 모델](COMSOL/WeakForm_1D_Check.mph) · [3D 제출 모델과 실행 방법](#7-재현-순서와-결과-해석-범위) · [네 케이스 결과표](results/COMSOL/Case_Summary.csv)

### 분석을 따라 읽는 순서

처음 보면 **1D에서 열이 어느 방향으로 드나드는지 → 3D에서 그 열을 어디에 넣었는지 → 들어간 열이 얼마나 남고 빠져나갔는지** 순으로 읽으면 된다. 1D에서는 해석해를 구할 수 있어 방정식과 경계조건을 검산했다. 3D에서는 Simulink가 준 실제 제동 이력을 경계 열원으로 넣고, 시간별 온도 분포를 계산했다. 열수지의 작은 잔차는 이 두 계산 사이에서 단위와 부호가 맞았는지를 확인하는 지표다.

## 1. 열전달 지배방정식과 부호

Fourier 법칙에서 전도 열유속 벡터 $\mathbf q=-k\nabla T$는 높은 온도에서 낮은 온도로 향한다. 법선 $\mathbf n$은 해석 영역 바깥쪽을 향한다. 따라서 $\mathbf q\cdot\mathbf n$은 나가는 열유속이고, 모델에 들어오는 방향을 양수로 정의한 값은 다음과 같다.

$$
q_\mathrm{in}''=-\mathbf q\cdot\mathbf n=k\nabla T\cdot\mathbf n.
$$

체적당 에너지 보존식에 Fourier 법칙을 대입한다. $T$는 온도, $\rho$는 밀도, $c_p$는 비열, $k$는 열전도율, $\mathbf u$는 재료의 이동 속도, $Q$는 체적당 열원이다.

$$
\rho c_p\left(\frac{\partial T}{\partial t}+\mathbf u\cdot\nabla T\right)
=\nabla\cdot(k\nabla T)+Q.
$$

$\rho c_p\partial T/\partial t$는 온도를 올리는 데 필요한 열저장률, $\rho c_p\mathbf u\cdot\nabla T$는 정해진 공간에서 재료의 움직임에 따른 열 이류, $\nabla\cdot(k\nabla T)$는 전도로 들어오고 나가는 열의 차이다. 모든 항의 단위는 W/m³다. 디스크–패드 마찰열은 접촉 **경계**에서 입력하므로 이번 3D 모델의 내부 체적 열원은 $Q=0$으로 뒀다.

정지한 평판의 정상 문제는 $\partial T/\partial t=0$, $\mathbf u=0$, $Q=0$을 대입한 경우다. 이동과 열저장을 걷어내면 전도항과 경계 조건만 남아 부호를 하나씩 확인할 수 있다. [COMSOL Heat Transfer in Solids](Reference.md#manual-comsol-solids)

## 2. 1D Weak Form 검산

### 2.1 강형과 경계조건

두께 $L=20$ mm인 균일 평판의 $x=0$에 열을 넣고, 반대 면 $x=L$은 외기와 대류로 열을 교환한다. 단위 면적당 식을 사용했다.

<div align="center">

| 입력 | 값 |
| --- | ---: |
| 두께 $L$ | 0.020 m |
| 열전도율 $k$ | 20 W/(m·K) |
| 가열면 열유속 $q_0''$ | 1,000 W/m² |
| 냉각면 대류계수 $h$ | 50 W/(m²·K) |
| 외기 온도 $T_\infty$ | 20 °C (293.15 K) |

</div>

평판 내부에서 열이 생성되지 않고 물성이 일정하므로 $\frac{d}{dx}(kT')=0$이며, 온도 기울기도 일정하다. $x=0$의 외향 법선은 $-1$, $x=L$의 외향 법선은 $+1$이다.

$$
\begin{aligned}
x=0 &: \quad q_\mathrm{in}''=-kT'(0)=q_0'',\\
x=L &: \quad q_\mathrm{in}''=kT'(L)=h\big(T_\infty-T(L)\big).
\end{aligned}
$$

가열면에서 $q_\mathrm{in}''=+1{,}000$ W/m²이고, 정상 상태의 냉각면에서는 같은 양이 빠져나가므로 $q_\mathrm{in}''=-1{,}000$ W/m²다. 두 면의 외향 법선이 반대이기 때문에 양쪽 모두 동일한 음의 온도 기울기와 양립한다.

### 2.2 해석해

가열면 조건으로 $T'(x)=-q_0''/k=-50$ K/m를 얻는다. 냉각면에서 $q_0''=h(T(L)-T_\infty)$이므로 그 면의 온도는 40 °C다. 이 값에서 일정 기울기로 왼쪽으로 적분하면

$$
T(x)=T_\infty+q_0''\left(\frac1h+\frac{L-x}{k}\right).
$$

대류의 면적당 열저항 $1/h=0.020$ m²·K/W는 20 K의 온도차를, 평판의 $L/k=0.001$ m²·K/W는 1 K의 온도차를 만든다. 그래서 가열면 41.00 °C, 중간면 40.50 °C, 냉각면 40.00 °C가 된다. 왼쪽이 뜨겁고 오른쪽으로 1 K 내려가는 온도 분포까지 검산 기준으로 삼았다.

### 2.3 강형을 약형으로 변환

강형 $-(kT')'=0$에 시험함수 $w(x)$를 곱해 적분한 뒤 부분적분한다.

$$
-\int_0^L w(kT')'\,dx
=\int_0^L kT'w'\,dx-\left[wkT'\right]_0^L=0.
$$

경계항을 오른쪽으로 보내면 $[wkT']_0^L=w(L)kT'(L)-w(0)kT'(0)$이다. 각 면의 외향 법선을 반영한 $q_\mathrm{in}''$를 대입하면

$$
\int_0^L kT'w'\,dx=w(0)q_0''+w(L)h\big(T_\infty-T(L)\big).
$$

미분 차수가 2차에서 1차로 낮아진다. 가열면의 열유속과 냉각면의 대류 조건은 경계 적분에서 자연스럽게 들어온다. 대류의 $T$ 항을 왼쪽으로 옮겨 놓으면 유한요소 조립에서 냉각이 어디에 들어가는지 보인다.

$$
\int_0^L kT'w'\,dx+hT(L)w(L)=q_0''w(0)+hT_\infty w(L).
$$

선형 요소 하나로 원리를 검산할 수 있다. 형상함수 $N_1=1-x/L$, $N_2=x/L$를 쓰면 전도 행렬은 $(k/L)\left[\begin{smallmatrix}1&-1\\-1&1\end{smallmatrix}\right]$이고, 대류는 냉각면 자유도의 대각항에 $h$를 더한다. 오른쪽 벡터에는 가열면 $q_0''$와 냉각면 $hT_\infty$가 들어간다. 이 계에서 두 절점은 각각 314.15 K와 313.15 K가 된다. 이 한 요소 계산은 부호와 단위를 확인하기 위한 손계산이다. 제출 모델은 COMSOL이 생성한 1D 메시를 사용한다. [COMSOL 약형 구현 설명](Reference.md#blog-comsol-weak-form)

### 2.4 COMSOL에서 두 방식으로 풀어 비교

한 형상에서 **Heat Transfer in Solids**의 온도 `T`와 **Weak Form PDE**의 독립 미지수 `Tw`를 같은 Stationary Study로 계산했다. 약형 인터페이스에는 위 식 전체에 −1을 곱해 체적과 경계의 합이 0이 되는 아래 표현을 넣었다. 체적항과 양쪽 경계항을 함께 부호 변환해야 같은 해를 얻는다.

<div align="center">

| 구간 | 내장 Heat Transfer | 직접 입력한 Weak Form PDE |
| --- | --- | --- |
| 구간 내부 | 재료에 `k0` 지정 | `-k0*Twx*test(Twx)` |
| 가열면 $x=0$ | `q0_input = q0` | `q0*test(Tw)` |
| 냉각면 $x=L$ | `q0_input = h0*(Tamb-T)` | `h0*(Tamb-Tw)*test(Tw)` |
| 해석해 | `T_exact = Tamb+q0*(1/h0+(L-x)/k0)` | 동일한 해석식을 기준으로 비교 |

</div>

`test(Twx)`는 시험함수의 $x$ 미분이고, 경계의 `test(Tw)`는 시험함수 자체다. `Peak temperatures and errors against analytical solution`에서 영역 최대 온도와 $\max |T-T_\mathrm{exact}|$, $\max |T_w-T_\mathrm{exact}|$를 평가했다. 검산에서는 두 최대 오차가 각각 10⁻⁶ K 이하인지 확인했다.

<div align="center">

| 비교 | 평판의 최고온도 |
| --- | ---: |
| 해석해 | 41.00 °C |
| 직접 입력한 Weak Form PDE | 41.00 °C |
| 내장 Heat Transfer | 41.00 °C |

</div>

세 결과가 일치하는 것으로 **자연경계 열유속의 방향, 대류항의 부호, 시험함수를 사용한 전도항의 구현**을 확인했다. 이 검산은 3D 모델에서 사용하는 물성, 마찰열 모델, 메시 수렴성에는 별도의 평가가 필요하다는 점과 구분된다. [1D 모델](COMSOL/WeakForm_1D_Check.mph)

## 3. Simulink에서 COMSOL로 하중 전달

### 3.1 왜 앞왼쪽 바퀴(FL)인가

Test 2의 네 케이스는 60 km/h, 목표 감속도 4.0 m/s², 페달 입력 1.000 s, 노면 μ=0.9 또는 0.2를 사용한다. 각 케이스의 FL과 FR에서 휠 각속도, 실제 마찰토크, 압착력 이력이 일치했다. 그 두 바퀴가 전체 마찰 일의 96.4~98.4%를 차지했다. 따라서 앞왼쪽 디스크와 패드를 한 노면 안에서 A/B 비교의 대표로 선택했다. [μ=0.9 휠별 검산](results/COMSOL/Wheel_Load_Verification_mu09.csv) · [μ=0.2 휠별 검산](results/COMSOL/Wheel_Load_Verification_mu02.csv)

### 3.2 제동 구간 정렬과 입력 신호

1. Simulink 원시 로그에서 동일한 페달 입력 시각과 케이스별 최초 `standstill > 0.5`를 찾는다. 페달 입력을 $t=0$으로 옮겨 네 하중 파일의 시작점을 맞췄다. 이것이 열해석 시간축이다.
2. 네 바퀴별 연계 CSV를 읽어 원시 시계열과 시간벡터가 일치하는지 확인한다. 실제 마찰토크와 각속도를 곱한 $P_f(t)=|T_f(t)\omega(t)|$의 단위는 W다. 이 값은 **회생분을 제외한** 한 바퀴 디스크 양면의 마찰동력이다.
3. 사다리꼴 적분으로 각 바퀴의 $E_f=\int P_f\,dt$를 계산한다. 각 바퀴 CSV의 누적 열과 일치하는지, 네 바퀴를 더하면 `AB_metrics.csv`의 차량 전체 마찰 일과 맞는지 확인한다.
4. FL 신호를 기본 1 ms 간격으로 줄이되 최대 마찰동력 표본과 정확한 첫 정차 표본을 남긴다. 표본을 줄이기 전과 후의 FL 에너지 차이를 상대 허용오차 $5\times10^{-5}$로 비교한다.
5. COMSOL Global Definitions의 `testLoads`에 CSV를 내장하고, 시간에 대한 선형 보간을 사용한다. 외삽은 끝값 고정으로 설정했으며, Study는 첫 정차 시각에서 종료한다.

<div align="center">

| COMSOL 함수 | 의미와 사용처 |
| --- | --- |
| `P_brake(t)` [W] | 양쪽 패드의 총 마찰동력. 한 면의 입열에는 $P_\mathrm{brake}(t)/2$를 사용 |
| `omega_w(t)` [rad/s] | 실제 휠·로터 각속도. 로터 이류 속도장에 사용 |
| `F_pad(t)` [N] | 한 면의 압착력. 출력 이력과 상대 마모 평가에 사용 |

</div>

노면 μ는 타이어–도로 접지의 피크로, 패드–디스크 마찰계수 $\mu_p=0.38$과 물리적 의미가 다르다. 압착력은 $F_c=|T_f|/(2\mu_pr_\mathrm{eff})$의 등가 관계를 따르고 $r_\mathrm{eff}=0.125$ m다. COMSOL 열접촉 전도도는 압착력에 의존시키지 않고 고정값을 줬다. [μ=0.9 제출 입력](COMSOL/mu_09) · [μ=0.2 제출 입력](COMSOL/mu_02)

### 입력 CSV의 동력 한 값을 열유속으로 바꾸기

예로 A-02의 피크 발열은 앞왼쪽 바퀴 **양쪽 패드 합계**로 약 23.73 kW다. 반쪽 로터와 패드 한 장을 해석하는 접촉면에는 그 절반인 약 11.86 kW가 들어간다. 이를 접촉 면적 약 0.003544 m²로 나누면 약 **3.35 MW/m²**의 경계 열유속이다. 이 예에서 kW는 한 접촉면에 들어가는 동력, MW/m²는 면적당 열유속이며, 이를 시간 적분한 J는 누적 입열이다. 모델과 CSV를 비교할 때는 반쪽과 전체를 같은 기준으로 환산해 읽는다.

## 4. 3D 열해석 모델

### 4.1 형상과 물성

COMSOL Brake Disc 예제의 형상을 바탕으로 로터 외경을 355 mm로 조정했다. 로터 총 두께 25 mm의 절반인 12.5 mm와 패드 한 장을 모델링했다. 보스는 예제 형상을 사용했고, 패드는 로터 표면 위치의 작업평면 윤곽을 10 mm 돌출해 만들었다. Form Union 뒤 디스크 판과 보스가 도메인 1·2, 패드가 도메인 3이다. 도메인 3개와 경계 18개의 토폴로지를 매번 확인해 기존 선택 집합이 유효한지 점검했다. 접촉은 경계 11, 로터 중앙 절단면은 경계 3이다.

<div align="center">

| 열물성 | 디스크·보스 | 패드 | 단위 |
| --- | ---: | ---: | --- |
| 열전도율 $k$ | 82 | 8.7 | W/(m·K) |
| 밀도 $\rho$ | 7,870 | 2,000 | kg/m³ |
| 비열 $c_p$ | 449 | 935 | J/(kg·K) |
| 열확산율 $k/(\rho c_p)$ | $2.32\times10^{-5}$ | $4.65\times10^{-6}$ | m²/s |

</div>

물성은 예제 Table 1을 두 시스템에 동일하게 적용했다. 디스크의 열확산율은 패드의 약 5배여서 같은 시간에 열이 내부로 더 빠르게 퍼진다. [COMSOL Brake Disc 예제](Reference.md#manual-comsol-disc)

### 4.2 회전 디스크와 정지 패드

형상은 공간상의 위치를 고정하고 로터 재료가 $z$축을 중심으로 움직이는 이류를 계산한다. 위치 $\mathbf r=(x,y,0)$에 대해 $\boldsymbol\omega\times\mathbf r=(-\omega y,\omega x,0)$다. COMSOL **Translational Motion**에서 디스크와 보스에 `-y*omega_w(t)/1[rad]`, `x*omega_w(t)/1[rad]`, `0[m/s]`를 지정했다. 패드에는 $\mathbf u=0$을 적용했다. 이 항으로 디스크에 생긴 열이 접촉 영역에서 바깥 원주 방향으로 이동하는 효과를 반영했다.

### 4.3 초기 조건과 열경계

<div align="center">

| 적용 위치 | COMSOL 설정 | 열유속의 의미 |
| --- | --- | --- |
| 도메인 전체 | 초기온도 20 °C | 제동 시작 시 초기 저장열을 기준온도에서 0으로 계산 |
| 로터 중앙 절단면(경계 3) | 대칭·단열, $q_\mathrm{in}''=0$ | 모델링한 축방향 반쪽과 나머지 반쪽 사이에 순열교환 0 가정 |
| 외기 노출면(선택 `sel4`) | `Heat Flux`, $h=25+3=28$ W/(m²·K), $T_\infty=20$ °C | $q_\mathrm{in}''=h(T_\infty-T)$, 표면이 뜨거울 때 음수. 3은 선형화한 복사 계수 |
| 로터–패드 경계 11 | `Thermal Contact`, 등가 얇은 저항층, $h_\mathrm{contact}=1{,}500$ W/(m²·K) | $R_\mathrm{eq}=1/h_\mathrm{contact}\approx6.67\times10^{-4}$ m²·K/W로 두 면의 온도차에 따른 열교환을 계산 |
| 같은 접촉 경계 | `Thermal Friction / Heat rate`, `P_brake(t)/2` | 한쪽 접촉면의 발열을 면적에 나누고 Charron 관계로 두 재료에 분배 |

</div>

한 면의 면적은 $A_c=0.00354402536$ m²다. 양면 총동력 $P_f$에서 한 면 열원은 $P_\mathrm{face}=P_f/2$이고, 접촉면에 고르게 입력한 발열 유속은 $q_\mathrm{gen}''=P_\mathrm{face}/A_c$다. 예를 들어 A-02의 피크 23.73 kW에서 한 면 열원은 약 11.86 kW, 면적당 약 3.35 MW/m²다. 이 열은 디스크와 패드가 나눠 받는다.

Charron 관계는 두 재료의 열침투율 $e=\sqrt{k\rho c_p}$를 사용한다. 디스크 측 발열 분배율을 $r_d=e_d/(e_d+e_p)$로 쓰면 위 물성에서 약 0.808이고, 패드 측은 약 0.192다. 이는 **새로 발생하는 마찰열의 분배**다. 접촉 저항이 계산하는 온도차에 의한 열교환은 디스크에서 나간 만큼 패드에 들어가는 별도의 항이다. 두 물체의 에너지 수지를 합하면 접촉 열교환은 상쇄되고 마찰열 총합만 남는다. [COMSOL 열접촉·Charron 열분배 출처](Reference.md#manual-comsol-contact)

### 4.4 3D 약형과 유한요소 조립

각 도메인에서 지배방정식에 시험함수 $w$를 곱해 적분한다. 발산 정리로 전도항을 부분적분한다.

$$
\begin{aligned}
-\int_\Omega w\,\nabla\cdot(k\nabla T)\,d\Omega
&=\int_\Omega k\nabla w\cdot\nabla T\,d\Omega
-\int_{\partial\Omega}w\, k\nabla T\cdot\mathbf n\,d\Gamma,\\[3pt]
\int_\Omega \rho c_p w\frac{\partial T}{\partial t}\,d\Omega
+\int_\Omega \rho c_p w\,\mathbf u\cdot\nabla T\,d\Omega
+\int_\Omega k\nabla w\cdot\nabla T\,d\Omega
&=\int_{\partial\Omega}w\,q_\mathrm{in}''\,d\Gamma.
\end{aligned}
$$

첫 줄에서 옮긴 경계항이 둘째 줄의 오른쪽에 나타난다. 여기에는 접촉 두 면으로 분배된 마찰열, 온도차에 의한 열교환, 외기 냉각이 각각 포함된다. 대칭면은 열유속이 0이므로 기여가 없다. 외기 항을 왼쪽으로 정리하면 $\int_{\Gamma_\mathrm{air}} h\,wT\,d\Gamma$가 되고 오른쪽에는 $\int_{\Gamma_\mathrm{air}}h\,wT_\infty\,d\Gamma$가 남는다. 1D 냉각면에서 확인한 Robin 조건과 같은 구조다.

요소 안에서 $T_h=\sum_j N_j T_j$로 온도를 보간하고 $w=N_i$를 대입하면 시간 미분 항은 질량 행렬 $M_{ij}=\int \rho c_p N_iN_j\,d\Omega$, 회전 이류 항은 $C_{ij}=\int\rho c_p N_i\,\mathbf u\cdot\nabla N_j\,d\Omega$, 전도 항은 $K_{ij}=\int k\nabla N_i\cdot\nabla N_j\,d\Omega$가 된다. 냉각과 접촉의 열교환은 면 적분으로, 마찰열은 경계 하중 벡터로 조립된다. 3D에서는 이 식을 수작업으로 입력하는 대신 **Heat Transfer in Solids**, **Thermal Contact** 및 경계 노드가 조립을 담당한다. 직접 작성한 Weak Form PDE는 위 1D 검산에서 사용했다.

### 4.5 메시와 시간 적분

먼저 로터 측 기준면의 노출면·보스 접합면·패드 접촉면(경계 4·7·11)에 자유 삼각형 표면 메시를 생성했다. 전역 크기는 Fine(약 3.55~28.4 mm)이고, 기준면 표면 삼각형 604개가 두께 방향으로 스윕된다. 로터·보스·패드에는 4층의 스윕을 적용해 체적 요소 3,248개를 사용했다. 네 케이스의 메시와 물성은 동일하게 유지했다.

Time Dependent Study는 BDF로 적분했다. 최대 내부 시간 간격은 0.02 s, 상대 허용오차는 0.001이다. 기본 결과 출력 간격도 0.02 s이며, 이 간격의 배수에 해당하지 않는 정확한 첫 정차 시각을 출력 목록에 추가했다. 입력 하중의 1 ms 간격, BDF의 적응 시간 간격, 결과 표의 20 ms 출력 간격은 각각 다른 설정이다. 저장된 최고온도는 출력 시간과 메시로 평가한 값이다.

<p align="center"><a href="presentation/figures/comsol-swept-mesh.png"><img src="presentation/figures/comsol-swept-mesh.png" width="300" alt="제출 모델의 디스크·패드 스윕 메시"></a></p>

## 5. 에너지 검산과 온도 결과

COMSOL 모델은 한 면을 계산하므로 아래 에너지는 모두 다시 **한 바퀴 양면** 기준으로 환산했다.

$$
\begin{aligned}
E_\mathrm{in}(t) &= 2\int_0^t P_\mathrm{face}(\tau)\,d\tau,\\
\Delta U(t) &= 2\sum_{i=\text{disc,pad}}\int_{\Omega_i}\rho_i c_{p,i}(T-T_\mathrm{init})\,d\Omega,\\
E_\mathrm{out}(t) &= 2\int_0^t\!\int_{\Gamma_\mathrm{air}} h(T-T_\infty)\,d\Gamma\,d\tau.
\end{aligned}
$$

접촉면 적분 연산자 `intop1`은 발열률을, 외기 노출면의 `intop2`는 방열률을 평가한다. `W_prod`와 `W_diss`는 반쪽 모델의 누적 입열과 방열이다. 출력 시 각각 2배하고, 저장열도 디스크·패드의 체적적분 합을 두 배 한다.

두 가지의 오차를 따로 봤다. **입열 전달 오차**는 Simulink의 FL 마찰 일과 COMSOL 입열을 비교한다. **열수지 잔차**는 COMSOL 내부에서 $\Delta U+E_\mathrm{out}$이 $E_\mathrm{in}$을 재현하는지 본다.

$$
\varepsilon_\mathrm{in} = 100\frac{E_\mathrm{in}-E_{f,\mathrm{Simulink}}}{E_{f,\mathrm{Simulink}}}, \qquad
\varepsilon_\mathrm{balance}=100\frac{|E_\mathrm{in}-\Delta U-E_\mathrm{out}|}{E_\mathrm{in}}.
$$

<div align="center">

| 케이스 | 첫 정차 (s) | Simulink 마찰 일 (kJ) | COMSOL 입열 (kJ) | 입열 차이 | 디스크 피크 (°C / s) | 패드 피크 (°C / s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A-09 | 6.672 | 97.757 | 97.740 | −0.017% | 90.45 / 1.94 | 288.30 / 1.98 |
| B-09 | 6.694 | 97.972 | 97.972 | −0.001% | 90.73 / 1.90 | 288.81 / 1.94 |
| A-02 | 12.848 | 65.353 | 65.418 | +0.100% | 52.93 / 6.08 | 120.73 / 3.16 |
| B-02 | 11.410 | 72.922 | 72.913 | −0.012% | 50.10 / 5.24 | 128.83 / 3.48 |

</div>

예를 들어 A-02의 최종 입열 65,417.92 J는 저장열 64,924.06 J와 방열 493.81 J로 회계가 닫힌다. 반올림 전 잔차는 약 0.0445 J이며 입열 대비 약 0.000068%다. 네 케이스의 최대 입열 차이는 0.10%, 정차 시 열수지 잔차 절댓값은 모두 0.001% 미만이었다. 시간과 최고온도는 첫 페달 입력을 기준으로 한 결과표에서 읽었다. [A-02 온도·에너지 이력](results/COMSOL/A-02_thermal_history.csv) · [전체 결과값](results/COMSOL/Case_Summary.csv)

고마찰의 A/B 최대온도 차이는 디스크 0.28 °C, 패드 0.52 °C였다. 저마찰에서 B는 순간 최대 마찰동력이 23.73 → 20.49 kW로 낮았지만 FL 누적 마찰 일이 65.35 → 72.92 kJ로 늘었다. 디스크 최고온도는 2.82 °C 낮고 패드 최고온도는 8.10 °C 높았다. 디스크와 패드의 표에 적은 시각은 각 부품이 각자의 최고온도에 도달한 시각이다. 같은 노면의 3D 그림은 공통 색 범위로 비교하며, 각 시스템의 디스크 피크에서 캡처했다.

### 실제 결과에서 검산값을 찾는 방법

[A-02 이력 CSV](results/COMSOL/A-02_thermal_history.csv)의 마지막 행을 보면 `energy_input_J`가 들어온 에너지, `energy_stored_J`가 디스크와 패드에 남은 에너지, `energy_exterior_J`가 외기로 빠져나간 에너지다. 셋 모두 **한 바퀴 양면** 기준이므로 다시 2배 하지 않는다. `disc_max_rise_K`와 `pad_max_rise_K`는 20 °C 초기값을 기준으로 한 온도 상승이다. 숫자에 20을 더하면 결과표의 섭씨 온도와 비교할 수 있고, `avg_rise` 계열은 각 재료의 체적 평균 상승값이다.

온도 분포 그림은 **각 모델의 디스크가 가장 뜨거웠던 순간**을 비교한다. A-02의 디스크 피크는 6.08 s, B-02는 5.24 s였다. 패드의 피크는 그보다 앞선 3.16 s와 3.48 s에 발생했다. 따라서 분포 그림과 최고 패드 온도 표는 서로 다른 시간을 가리킬 수 있다. 먼저 시간 이력에서 피크 위치를 찾고, 같은 색 범위의 분포 그림에서 열점 위치를 비교했다.

<p align="center"><a href="presentation/figures/comsol-thermal-history-mu02.png"><img src="presentation/figures/comsol-thermal-history-mu02.png" width="530" alt="μ=0.2 마찰동력, 누적 마찰 일, 디스크 및 패드 온도 시계열"></a></p>

[μ=0.9 온도 이력](presentation/figures/comsol-thermal-history-mu09.png) · [μ=0.2 System A 3D 온도](presentation/figures/comsol-temperature-a-mu02.png) · [μ=0.2 System B 3D 온도](presentation/figures/comsol-temperature-b-mu02.png)

## 6. Archard 상대 마모 계산

Archard 모델에서 마모 깊이 변화율을 $\dot d=k_s p_n v_\mathrm{slip}$으로 놓는다. 여기서 $p_n$은 패드–로터 접촉압이고 $v_\mathrm{slip}$은 그 표면의 상대 속도다. 이 속도는 타이어 슬립률과 별개다. 표면 속도를 $r_\mathrm{eff}|\omega|$로 대표시키고 접촉압을 면적 적분하면 한쪽 패드의 압착력 $F_c$가 된다. 그래서 체적 마모는 같은 재료에서 다음 적분에 비례한다.

$$
J_w=\int_0^{t_\mathrm{stop}} F_c(t)r_\mathrm{eff}|\omega(t)|\,dt,\qquad
V_i\approx k_{s,i}J_w.
$$

재료별 $k_{s,i}$를 A/B에 같게 놓으면 상대 체적 마모비는 $J_{w,B}/J_{w,A}$다. 이번 모델에서는 $T_f=2\mu_pr_\mathrm{eff}F_c$와 일정한 $\mu_p=0.38$을 사용하므로 $J_w=E_f/(2\mu_p)$로도 확인할 수 있다. $J_w$의 단위는 N·m이며, 수치의 변화는 마찰 일과 같은 비율이다.

<div align="center">

| 노면 | A의 $J_w$ (kN·m) | B의 $J_w$ (kN·m) | 상대 마모 변화 |
| --- | ---: | ---: | ---: |
| μ=0.9 | 128.63 | 128.91 | +0.22% |
| μ=0.2 | 85.99 | 95.95 | +11.58% |

</div>

이 값은 고정한 재료와 등가 접촉 조건에서의 상대 지표다. 절대 마모량에는 재료별 비마모계수, 국부 마모 깊이에는 접촉압과 표면 속도의 분포가 필요하다. [Archard, Contact and Rubbing of Flat Surfaces](Reference.md#paper-archard)

## 7. 재현 순서와 결과 해석 범위

<div align="center">

| 목적 | 파일 |
| --- | --- |
| 1D 정상 열전도·약형 검산 | [WeakForm_1D_Check.mph](COMSOL/WeakForm_1D_Check.mph) |
| 고마찰 μ=0.9 | [System A](COMSOL/mu_09/09SystemA.mph) · [System B](COMSOL/mu_09/09SystemB.mph) · [시간–하중 CSV](COMSOL/mu_09) |
| 저마찰 μ=0.2 | [System A](COMSOL/mu_02/02SystemA.mph) · [System B](COMSOL/mu_02/02SystemB.mph) · [시간–하중 CSV](COMSOL/mu_02) |

</div>

1. **1D 검산** — COMSOL Multiphysics 6.4에서 평판 모델을 열고 **Stationary → Compute**를 실행한다. **Results → Analytical, built-in Heat Transfer and Weak Form PDE**에서 세 온도 곡선을 확인한다. 가열면 온도와 최대 절대오차를 비교하려면 **Derived Values → Peak temperatures and errors against analytical solution**의 값을 새로 평가한다.
2. **하중 검산** — 각 노면 폴더의 `A_FL_import.csv`와 `B_FL_import.csv`에서 시간, 양면 마찰동력, 각속도, 한 면 압착력 열을 확인한다. 연속 두 표본의 시간 간격과 동력 평균을 곱해 더하면 누적 마찰 일을 구할 수 있다. 두 입력의 첫 샘플은 페달 입력 시점이고 마지막 샘플은 각 케이스의 첫 정차다. [고마찰 휠별 검산](results/COMSOL/Wheel_Load_Verification_mu09.csv) · [저마찰 휠별 검산](results/COMSOL/Wheel_Load_Verification_mu02.csv)
3. **3D 해석 확인** — 노면별 제출 모델에서 **Global Definitions → Interpolation**을 열어 `P_brake`, `omega_w`, `F_pad`를 확인한다. 파일에 가공한 CSV가 내장되어 있다. **Heat Transfer in Solids**에서 회전, 대류와 열접촉 조건을 확인하고 **Results → 3D temperature / Interface temperature**에서 해석 결과를 본다. **Tables → Test2 thermal history**는 발표에 사용한 저장 이력이다.
4. **3D 재계산** — **Study → Test2 | pedal input to standstill → Compute**로 해당 조건을 다시 계산할 수 있다. 계산을 바꿨다면 현재 결과 데이터 세트를 지정해 **Derived Values**의 최대온도와 저장열 적분을 다시 평가한다. 발표용 네 케이스를 COMSOL 6.4에서 재계산했을 때 저장 결과 대비 각 부품 최고온도 차이는 0.001 °C 미만이었다. [열해석 요약값](results/COMSOL/Case_Summary.csv)

이번 해석은 FL 반쪽 형상과 일정 물성·경계조건에서 두 제동 조합의 온도 응답을 비교한 것이다. 로터 통풍로, 실제 패드 윤곽, 허브 및 휠을 통한 방열, 고온에서 바뀌는 물성·마찰계수는 간소화했다. 에너지 보존과 해석 재실행을 점검했으며, 온도 극값의 메시·시간 간격 수렴과 실측 온도와의 대조는 후속 검증 항목이다.
