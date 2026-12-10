# 단일 바퀴 회생–EMB 제동 모델

## 전체 시스템을 읽는 순서

이 모델은 **운전자 감속 요구 → 목표 감속도 성형 → ABS 허용 토크 → 회생·EMB 배분 → 실제 제동 → 차량·바퀴 운동 → 슬립 피드백**을 반복한다. 회생제동은 구동모터가 에너지를 회수하는 동작이고, EMB 모터는 패드를 눌러 마찰제동을 만드는 동작이다.

```mermaid
flowchart LR
    Input[TestInputs] --> Ref[DecelReference]
    Ref --> ABS[SlipABS]
    ABS --> Coord[BrakeCoordinator]
    Coord --> Regen[RegenDrive]
    Coord --> Servo[EMBController]
    Servo --> EMB[EMBPlant]
    Regen --> Car[QuarterVehicleWheel]
    EMB --> Car
    Car --> Tire[TireRoad]
    Tire --> Car
    Tire --> ABS
    Regen --> Coord
    EMB --> Coord
    EMB --> Servo
    Car --> Metrics
    Regen --> Metrics
    EMB --> Metrics
    Metrics -->|SOC| Regen
```

차량 속도 `v`, 휠 속도 `omega_w`, 두 실제 제동토크 `Tregen`, `Temb`가 피드백되어 다음 명령을 바꾼다. 제동토크는 휠 측 양의 크기, 종방향 가속도 `accel`은 감속할 때 음수다. 아래에서 감속 크기는 $d=-a_x$로 쓴다.

**현재 입력은 페달 동작을 목표 감속도 `d_raw`로 환산한 시험 신호다.** 예를 들어 페달 해제는 0.5초에 `d_raw`를 0에서 1.8 m/s²로 바꾸어 표현한다. 페달 개도에 따른 맵과 양의 추진토크에서 회생으로 넘어가는 구동계 응답은 다음 모델의 확장 항목이다. 브레이크 작동 설명도 이 감속 요구 입력을 기준으로 읽는다.

## Goto/From으로 연결된 신호

`send_태그` Goto에 들어간 신호는 같은 태그의 From에서 그대로 나온다. 예를 들어 `send_d_raw`와 `read_DecelReference_d_raw`는 `d_raw`를 전달하는 연결이다. Goto/From은 이 연결을 표시하는 블록이다. 제어 계산은 연결된 서브시스템에서 수행한다. 그림에서 선이 끊겨 보여도 From을 열어 `Goto Tag`를 확인하면 원래 신호를 찾을 수 있다.

| 태그 | 보내는 블록 | 받는 블록과 의미 |
| --- | --- | --- |
| `d_raw` | TestInputs | DecelReference의 감속 요구, Coordinator와 차량의 제동·정차 판단 |
| `d_ref`, `Treq` | DecelReference | ABS의 요구 토크, Coordinator의 저속 예측 |
| `B`, `abs_active`, `release` | SlipABS | Coordinator에 합산 허용 토크와 ABS 작동 상태 전달 |
| `Tregen_max` | RegenDrive | Coordinator가 사용할 수 있는 현재 회생 한도 |
| `Tregen_cmd`, `Temb_cmd`, `ready` | BrakeCoordinator | 회생 명령, EMB 토크 명령, 패드 접촉 전 대기 명령 |
| `iq_cmd` | EMBController | EMBPlant에 전달하는 모터 전류 명령 |
| `Tregen`, `Temb` | RegenDrive, EMBPlant | 차량에 작용하는 실제 토크, Coordinator의 토크 보상 기준 |
| `Fc`, `theta_e`, `omega_e` | EMBPlant | EMBController가 실제 압착력·모터 위치·속도를 확인 |
| `v`, `omega_w` | QuarterVehicleWheel | TireRoad에서 슬립 계산, 제어기의 차속 판단 |
| `Fx`, `lambda` | TireRoad | 차량·휠 운동의 타이어 힘, ABS가 확인하는 슬립 |
| `Pregen`, `SOC` | RegenDrive, Metrics | 회수 전력의 적분, 배터리 충전 상태의 회생 한도 피드백 |

제어기는 1 ms마다 갱신하고 차량·EMB 연속 상태는 0.1 ms 간격으로 적분한다. 제어기 입구의 Unit Delay는 직전 제어 주기의 측정값을 읽는다. 아래 순서는 신호의 의존관계를 따라 모델을 읽는 순서다.

## 동작 1. 가속페달에서 발을 떼어 회생제동을 시작할 때

**따라갈 블록**은 `TestInputs → DecelReference → SlipABS → BrakeCoordinator → RegenDrive → QuarterVehicleWheel → TireRoad`다.

1. `TestInputs`의 scenario 1이 0.5초에 `d_raw=1.8` m/s²를 요구한다.
2. `DecelReference`는 개선 모드에서 목표 감속도가 한 번에 커지지 않도록 변화율을 제한한다.

   $$\dot d_{ref}=\operatorname{clip}\left((d_{raw}-d_{ref})/\tau_d,-j_{max},j_{max}\right)$$

   이는 **목표 감속도에 적용한 1차 추종과 변화율 제한**이다. `clip`은 상·하한을 벗어나는 값을 경계값으로 제한한다. 코드에서는 이 변화율에 1 ms를 곱해 다음 목표값을 계산한다. 기본 $j_{max}$는 4 m/s³다.
3. `DecelReference`는 차량과 휠을 함께 감속시키는 데 필요한 토크를 계산한다.

   $$T_{req}=(m_qr_w+J_w/r_w)d_{ref}$$

   $m_qr_wd_{ref}$는 차량 질량을 감속시키는 토크이고, $J_wd_{ref}/r_w$는 회전하는 휠을 감속시키는 토크다. 작은 슬립의 구름 조건으로 유도한 요구량이다.
4. 슬립이 작으면 `SlipABS`는 $B=T_{req}$를 전달한다. `BrakeCoordinator`가 회생 한도 안에서 회생을 우선 배분한다. `RegenDrive`의 실제 토크는 $\tau_R\dot T_R+T_R=T_R^{cmd}$로 명령을 따라간다. 이는 모터 토크가 응답 시간 $\tau_R$를 두고 변하는 **1차 지연 모델**이다.
5. 실제 회생토크가 차량·휠을 감속시키고 `TireRoad`가 슬립을 다시 계산한다. `Metrics`에서 $j_x=da_x/dt$를 계산해 초기의 감속 충격이 줄었는지 확인한다.

이 동작에서는 회생제동을 시작하면서 제동토크가 증가한다. 다음의 동작 3·4는 제동 중 회생 가능 토크가 감소하는 경우다.

## 동작 2. 브레이크를 밟아 제동 요구를 키울 때

**따라갈 블록**은 `TestInputs → DecelReference → SlipABS → BrakeCoordinator`에서 회생 경로와 EMB 경로로 나뉜다. scenario 3·4는 급제동 요구를 `d_raw=6` m/s²까지 0.15초에 걸쳐 올린다.

1. `DecelReference`가 요구 토크 `Treq`를 만든다. 현재 코드는 `d_raw<4` m/s²인 일상 감속에 목표 저크 제한을 적용한다. 더 큰 요구는 시험에서 정한 급제동 램프를 따른다.
2. ABS가 개입하기 전 기본 배분은 다음과 같다.

   $$T_R^{cmd}=\min(B,T_{R,max}),\qquad T_E^{cmd}=B-T_R^{cmd}$$

   이는 **회생으로 만들 수 있는 제동토크를 먼저 쓰고 나머지를 마찰제동으로 채우는 배분식**이다. 개선 모드는 동작 3의 실제 EMB 토크 피드백도 사용한다.
3. 회생 명령은 `RegenDrive`로 간다. EMB 명령은 `EMBController → EMBPlant`로 가서 실제 압착력과 제동토크를 만든다. EMB 내부의 수식 흐름은 아래에 설명한다.
4. `QuarterVehicleWheel`은 두 실제 토크를 함께 받는다.

   $$m_q\dot v=-F_x,\qquad J_w\dot\omega_w=r_wF_x-T_R-T_E$$

   앞 식은 **차량의 병진 운동법칙**, 뒤 식은 **휠의 회전 운동법칙**이다. 타이어 힘이 차량을 감속시키면서 휠에는 굴려 주는 방향의 토크를 만들고, 회생과 EMB는 휠 회전을 줄인다. 적분기에서 차속·휠 속도를 계산한다.
5. `TireRoad → SlipABS` 피드백이 계속 작동하므로 급제동 중에는 동작 5의 토크 제한도 적용될 수 있다.

## 동작 3. 차속이 낮아져 회생제동이 줄어들 때

**따라갈 블록**은 `QuarterVehicleWheel → RegenDrive의 AvailableTorque → BrakeCoordinator → EMBController → EMBPlant → BrakeCoordinator → RegenDrive`다. scenario 1·2의 정차 과정에서 볼 수 있다.

1. `RegenDrive`는 휠 원주속도 $r_w\omega_w$가 5에서 1.5 m/s로 내려가면 회생 한도를 점차 낮춘다. `Tregen_max`가 Coordinator로 전달된다.
2. 개선 모드의 Coordinator는 $v_{pred}=v-Hd_{ref}$로 0.12초 뒤의 속도를 예측한다. 이는 **현재 감속이 잠시 유지된다고 가정한 속도 외삽**이다. 예상 속도에서 회생 한도가 낮아질 만큼 EMB를 먼저 가압한다.
3. `EMBPlant`에서 실제 `Temb`가 늘면 Coordinator가 그 값으로 남은 회생 명령을 정한다.

   $$T_R^{cmd}=\operatorname{clip}(B-T_E,0,T_{R,max})$$

   이 식은 **현재 실제 EMB 토크를 합산 허용 토크에서 뺀 나머지를 회생으로 채우는 피드백 배분**이다. 마찰제동이 명령보다 늦게 올라오는 동안 회생이 먼저 빠져 생기는 공백을 줄이려는 구조다.
4. `ready=1`이고 EMB 요구가 0이면 패드는 접촉점 0.03 mm 앞에 대기한다. 이후 힘을 만들기까지 이동해야 하는 간극을 줄이는 **접촉 전 위치 제어**다.
5. `Metrics`에서 실제 합산 토크 $T_R+T_E$와 예산 $B$의 차이를 확인한다. 공백은 부족 토크, 겹침은 과잉 토크로 집계한다.

## 동작 4. 배터리 충전 한도가 갑자기 낮아질 때

**따라갈 블록**은 `TestInputs(Pcharge) → RegenDrive → BrakeCoordinator → EMBController → EMBPlant → QuarterVehicleWheel`이다. scenario 2는 2초에 한 바퀴의 충전 한도를 20 kW에서 2.5 kW로 낮춘다.

1. `RegenDrive`는 충전 전력과 휠 속도로 허용 토크를 계산한다.

   $$T_{R,max}=q(\omega_w)\min\left(T_{wheel,max},\frac{P_{charge}}{\eta_R\max(\omega_w,\omega_\epsilon)}\right)$$

   이는 **전력 $P=T\omega$를 토크 한도로 바꾼 식**이다. $q$는 저속 페이드 계수이며, 현재 모델의 효율 $\eta_R$는 0.90이다. SOC가 0.95 이상이면 한도를 0으로 둔다.
2. 현재 충전 한도가 실제 회생토크에도 적용되어 `Tregen`이 감소한다. 이 시험의 한도 하락은 발생 시점에 입력된다.
3. Coordinator가 늘어난 부족분을 EMB에 요구한다. 패드 접근과 모터·기구의 응답 시간이 있어 실제 보충은 지연된다. 동작 3의 예측은 속도 기반이므로 이번 시험에서는 즉시 토크 감소의 최대 충격이 크게 남았다.
4. 결과의 `regen_loss_ABCD.png`에서 회생·EMB 실제 토크와 합산 토크 오차를 확인한다. 기준 대비 토크 부족 적분은 줄었고 최대 저크는 약 75 m/s³였다. 이 항목은 다음 제어 개선 대상으로 기록한다.

## 동작 5. 미끄러운 노면에서 바퀴가 잠기려 할 때

**따라갈 블록**은 `QuarterVehicleWheel(v, omega_w) → TireRoad(lambda) → SlipABS(B) → BrakeCoordinator → RegenDrive와 EMB → QuarterVehicleWheel`이다.

1. `TireRoad`가 속도 차이를 무차원 슬립으로 바꾼다.

   $$\lambda=\frac{v-r_w\omega_w}{\max(v,v_\epsilon)},\qquad F_x=F_z\mu(\lambda)$$

   **슬립**은 차량이 전진하는 속도에 비해 휠이 얼마나 느리게 회전하는지 나타낸다. 충분한 차속에서 0은 구름 상태, 1은 휠 잠김에 해당한다. **타이어 식**은 수직하중과 슬립에 따른 마찰계수로 노면 제동력을 계산한다. 현재 곡선은 Burckhardt 경험식을 사용한다.
2. 저마찰에서는 같은 제동 요구에도 타이어가 전달할 수 있는 힘이 작아져 슬립이 커진다. 차속이 1.5 m/s보다 크고 슬립이 목표 0.12에 도달하면 ABS가 개입한다.
3. 연속값 PI는 $e=\lambda^*-\lambda$를 이용해 예산을 갱신한다.

   $$B[k]=\operatorname{clip}\left(B[k-1]+K_p(e[k]-e[k-1])+K_iT_se[k],0,T_{req}[k]\right)$$

   이는 **슬립 오차로 허용 토크를 증감하는 증분형 PI**다. 슬립이 지나치게 크면 오차가 음수가 되어 예산을 줄인다. 규칙 기반 비교군은 슬립 구간별 토크 증가·유지·감소를 사용한다.
4. `abs_active`, `release`, `B`가 Coordinator로 전달된다. ABS 작동 중에는 기본 배분을 사용하고, 감압 요구 또는 실제 토크의 예산 초과가 있으면 회생·EMB 명령을 각각 직전 값 이하로 제한한다. 이때 다른 제동기로 부족 토크를 다시 채우는 보상을 막아 ABS의 토크 감소 요구가 전달되도록 한다.
5. 줄어든 실제 토크가 휠 회전을 회복시키면 슬립도 달라진다. 같은 피드백을 반복하면서 잠김 시간·슬립 오차·정지거리를 측정한다.

## 동작 6. 정지 직전과 정차 유지

**따라갈 블록**은 `QuarterVehicleWheel(v) → DecelReference·SlipABS·BrakeCoordinator → EMBController → EMBPlant`다.

1. 차속 1.5 m/s 이하에서는 ABS를 종료하고, 감속 목표를 최대 0.5 m/s²로 낮춘다. 저속 변화의 매끄러움은 동작 2의 `d_raw<4` 조건에도 영향을 받는다.
2. 회생 한도가 저속 페이드로 0에 가까워지며 EMB가 정차 토크를 담당한다.
3. 차속 0.05 m/s 이하에서 Coordinator는 회생 명령 0과 EMB 유지 토크 80 N·m를 요구한다. 차량의 전진 가속도를 0으로 고정하는 간단한 정차 처리를 사용한다.
4. 성능표의 정지 판정 속도는 0.1 m/s다. 차속 0.2 m/s 이하의 정차 상태 전환은 저크 집계에서 제외하고, 저크는 20 ms 이동평균 후 차분한다. 이 기준과 마지막 상태 고정이 정차 충격 평가에 미치는 영향을 함께 읽어야 한다.

## EMB 명령이 실제 마찰제동으로 바뀌는 내부 과정

`EMBController`는 제동토크를 한 면의 목표 압착력으로 바꾼다. $\mu_p$는 패드 마찰계수, $r_{eff}$는 디스크 유효반경이다.

$$F_c^*=T_E^{cmd}/(2\mu_pr_{eff})$$

목표 힘에 해당하는 압축 변위와 모터 각도를 접촉 곡선의 역산으로 구하고, 현재 각도·압착력 오차에서 목표 모터 속도를 만든다. 내부 속도 PI는 실제 모터 속도와의 오차로 전류 명령 `iq_cmd`를 만든다. 현재 구현은 **위치·힘 오차를 이용한 속도 명령과 내부 속도 PI**이며, 초기 계획의 힘 PI 후보를 이 구조로 구체화했다.

`EMBPlant`에서는 다음 순서로 계산한다.

$$\tau_i\dot i_q+i_q=i_q^*,\qquad T_m=K_ti_q$$

첫 식은 **전류 폐루프의 1차 응답 근사**, 두 번째 식은 **전류와 모터 토크의 비례 관계**다.

$$J_e\dot\omega_e=K_ti_q-\alpha F_c-b_e\omega_e-T_C\tanh(\omega_e/\omega_s),\qquad \dot\theta_e=\omega_e$$

이는 **모터축 토크 평형**이다. 모터 토크에서 압착 부하와 마찰을 빼면 모터의 회전 가속도가 결정된다. 두 적분기가 모터 속도와 각도를 만든다. 여기서 $\alpha=p_s/(2\pi N)$는 감속기·스크루를 거쳐 각도를 직선 변위로 바꾸는 계수다.

$$\delta=\max(\alpha\theta_e-g_0,0),\qquad F_c=f(\delta),\qquad T_E=2\mu_pr_{eff}F_c$$

이는 **간극 → 접촉 압축 → 압착력 → 휠 제동토크**의 변환이다. `ContactForceTable`에는 현재 가정한 2차 곡선을 넣었다. COMSOL의 변위–힘 표를 확보하면 그 부분을 교체한다. 실제 `Fc`, `theta_e`, `omega_e`가 EMBController로 돌아가 다음 전류 명령을 바꾼다.

## 강의에서 배운 부분과 추가한 부분

강의 실습에서 Goto/From, MATLAB Function, Lookup Table, PID, 회전 관성, `tanh` 마찰, 모터·배터리 및 SOC 계산을 확인했다. 이 블록과 기초 수식은 강의의 연장으로 읽을 수 있다.

추가로 고지할 내용은 **Burckhardt 타이어 곡선, 제동 슬립에 적용한 증분형 PI와 ABS 상태 로직, EMB의 스크루·간극·압착력 관계, 저크 제한, 0.12초 속도 예측에 의한 토크 배분, 포화 시 적분 보정, 연속 플랜트와 샘플 제어의 연결 및 모델 자동 생성 API**다. 기본 PI·마찰·수치해법과 그 위에 추가한 구체적인 제어법을 구분했다.

## 사용 방법

MATLAB에서 이 폴더를 현재 폴더로 설정하고 다음 명령을 실행하면 10개 비교 시험과 결과 파일이 생성된다.

```matlab
summary = run_brake_project;
checks = verify_brake_project;
```

`results/metrics.csv`에는 감속·토크 오차, 저크, 슬립, 잠김 시간, 정지거리, 회수에너지가 기록된다. `simulation_results.mat`의 `logs`에는 모든 시험의 시계열이 들어 있다. `lift_comfort_signals.csv`는 기본 개선 모델의 시계열이다. 세 비교 그림에는 페달 해제, 회생 한도 감소, 저마찰 A–D 응답이 표시된다.

`verify_brake_project`는 플랜트 시간 간격을 절반으로 줄인 비교, ABS 우회 시 잠김 확인, 고마찰에서 저마찰로 넘어가는 시험을 실행한다. 이 결과는 `results/validation.csv`에 기록한다.

## 초기 실행 결과

MATLAB R2026a Update 3에서 기본 비교 10회와 추가 검산 3회를 실행했다. 다음 값은 이 모델의 초기 가정값에 대한 결과다.

| 항목 | 기본 제어 | 개선 제어 |
| --- | ---: | ---: |
| 페달 해제 최대 저크 | 46.30 m/s³ | 4.00 m/s³ |
| 페달 해제 RMS 저크 | 3.03 m/s³ | 1.08 m/s³ |
| 배터리 순회수에너지 | 10.797 Wh | 10.753 Wh |
| 정지거리 | 55.58 m | 58.05 m |
| 균일 저마찰 정지거리, A 대 D | 133.05 m | 95.95 m |
| 균일 저마찰 슬립 RMSE, A 대 D | 0.0790 | 0.0341 |

페달 해제의 에너지 유지율은 99.59%이고 정지거리는 2.48 m 증가했다. 저크는 20 ms 이동평균 후 차분하며 차속 0.2 m/s 이하의 정차 상태 전환을 집계에서 제외한다. 같은 기준으로 그림의 저크를 표시한다. A–D의 차이는 협조 배분과 ABS이며, 페달 해제 두 모델에는 목표 감속도 성형의 차이도 포함된다.

배터리 충전 한도를 예고 없이 낮추는 경우 최대 저크는 A 약 75.31, D 약 75.26 m/s³로 남았다. 이 시험의 합산 토크 부족 적분은 약 32.48에서 19.19 N·m·s로 감소했다. 즉시 회생 손실의 최대 충격을 줄이는 제어는 추가 개선 항목이다.

추가 검산에서 ABS 우회 시 3.15초의 잠김이 관측됐고 노면 전환 D 모델의 잠김 시간은 0이었다. 10회 기본 시험의 기계적 에너지 수지 오차는 최대 약 0.041%였다. 시간 간격 수렴 결과는 validation.csv에서 확인한다.

수식이나 연결을 수정한 뒤 모델을 재생성하려면 다음 명령을 실행한다.

```matlab
build_brake_model
```

재생성은 이 모델의 내용을 생성 스크립트 기준으로 다시 만든다. GUI에서 수정한 모델은 별도 이름으로 저장한 후 실행한다. 생성 스크립트는 MATLAB Function 블록에 `equations` 폴더의 함수를 내장하며, 매개변수는 모델 작업공간에 저장한다. 저장된 SLX의 기본 실행에 필요한 정보는 모델 안에 포함된다.

## 시험과 설정

`brake_parameters.m`에서 값과 단위를 확인한다. 이 파일을 바꾸고 `run_brake_project`를 실행하면 각 시험의 매개변수에 반영된다. `equations` 폴더의 함수식을 바꾸면 `build_brake_model`로 SLX에 다시 넣은 뒤 실행한다. GUI의 Run은 저장된 모델 작업공간 값을 사용한다. 한 조건만 시험할 때는 Model Explorer의 Model Workspace에서 `scenario`, `v0` 등 해당 값을 편집하고 Run을 누른다. `scenario` 1은 50 km/h에서 페달 해제, 2는 60 km/h에서 충전 한도의 즉시 하락, 3은 80 km/h의 균일 저마찰 급제동, 4는 마른 노면에서 저마찰 노면으로의 전환이다. 4번은 모델에서 선택할 수 있으며 기본 10회 비교에는 1–3번을 사용한다.

`comfort_enabled`는 일상 감속의 목표 저크 제한, `blend_enabled`는 저속 회생 페이드의 선행 EMB 가압과 간극 대기, `abs_mode`는 0 우회·1 규칙 기반·2 연속값 PI다. A–D 비교에서는 동일한 목표 감속 이력을 사용한다. 별도의 Lift_basic/Lift_comfort 비교에는 목표 저크 제한의 차이도 포함한다.

| 모델 | 협조제어 | ABS |
| --- | --- | --- |
| A | 기본 배분 | 규칙 기반 |
| B | 실제 EMB 출력 피드백·저속 예측·간극 대기 | 규칙 기반 |
| C | 기본 배분 | 연속값 PI |
| D | 실제 EMB 출력 피드백·저속 예측·간극 대기 | 연속값 PI |

## 물리 모델과 적용 범위

- 차량은 질량 450 kg에 해당하는 한 바퀴의 평지 직진 모델이다. 일정 수직하중과 양방향 타이어 종력을 사용한다. 주행저항과 차체 피치·수직운동은 후속 확장 항목이다.
- 타이어는 Burckhardt 곡선을 사용하며 저마찰 시험은 동일한 곡선 형태의 피크를 0.28로 낮춘 가정이다. 차속과 압착력은 플랜트에서 읽는 이상적 측정값이다.
- 회생 구동계는 1차 토크 응답, 저속 페이드, 휠 측 토크·배터리 충전 전력·SOC 한도를 포함한다. 휠에서 배터리까지의 효율은 0.90의 가정값이다.
- EMB는 전류 폐루프의 1차 응답, 모터축 관성·마찰, 이상 감속기·스크루, 초기 간극과 비선형 접촉력을 포함한다. 모터·기구·접촉·제어기의 수치는 초기 연구용 가정값이다. Park 논문의 하드웨어를 수치적으로 재현한 모델로 사용하려면 해당 장치의 파라미터 식별이 필요하다.
- `contact_delta`와 `contact_force`는 가정한 2차 힘 곡선을 표로 만든 값이다. COMSOL에서 구한 변위(m)와 한 면 압착력(N)의 단조 증가 표로 교체할 수 있다. 간극은 모델의 `emb_gap`에 한 번 반영한다.
- `Pregen`은 구동계에서 회수한 배터리 측 전력이다. `Pnet`은 여기서 EMB의 추정 전기 소비전력을 뺀 값이다. EMB 소비전력은 양의 모터 기계출력/효율과 구리손으로 근사한다. SOC는 정격 전압·Ah로 계산한 에너지 기반 상태다.
- 저속에서 ABS를 종료하고 감속 명령을 0.5 m/s² 이하로 낮춘다. 차속 0.05 m/s 이하의 전진 운동을 정차 상태로 취급하며, 정지 판정은 0.1 m/s를 사용한다. 실제 경사로 정차 유지는 추가 차량 모델이 필요하다.

## 문헌과 예제

1. Park·Choi·Hyun (2016)의 식 (8), (9), (13)을 EMB 토크 평형·전달기구·접촉 곡선의 근거로 사용한다. [논문](https://doi.org/10.7467/KSAE.2016.24.3.365)
2. Zhang 외 (2020)의 식 (1)–(4)를 차량·휠·타이어·슬립 운동의 근거로 사용한다. [논문](https://doi.org/10.1177/1687814020925222)
3. Li 외 (2022)의 식 (11)과 3.2절을 회생 토크 지연과 실제 마찰제동 출력을 활용한 배분의 참고로 사용한다. ABS의 PI와 구체적인 협조·서보 제어기는 이 프로젝트에서 선정했다. [논문](https://doi.org/10.1049/itr2.12177)
4. MathWorks의 한 바퀴 ABS와 회생–마찰제동 예제에서 모델의 기능 구분과 신호 구성을 참고했다. [ABS 예제](https://www.mathworks.com/help/simulink/slref/modeling-an-anti-lock-braking-system.html) · [회생–마찰제동 예제](https://www.mathworks.com/help/sdl/ug/regenerative-friction-braking-control.html)
