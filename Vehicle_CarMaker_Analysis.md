# CarMaker 차량 파라미터와 주행 리플레이

[프로젝트 README](README.md) · [출처와 적용 범위](Reference.md)

## Tesla Model Y RWD를 고른 이유와 적용한 수치

Model Y의 제동 승차감에 관한 차량 후기가 출발점이었다. CarMaker Basic Library에 있는 `Demo_Tesla_Y_Custom`을 쓰면 차량 파라미터를 추적할 수 있고, 단일 후륜모터로 회생하는 구조에서 **감속으로 후륜 하중이 줄어들 때 회생에 맡길 수 있는 토크가 어떻게 달라지는지** 살펴볼 수 있었다. Excel에는 355개 파라미터와 135개 표 행의 원본 키, 값, 차량 파일의 줄 번호를 기록했다. [CarMaker 차량 파라미터 추출표](CarMaker/Demo_Tesla_Y_Custom_Parameters.xlsx)

<div align="center">

| 항목 | 초기값 또는 데모에서 읽은 값 | 최종 Simulink 적용 |
| --- | --- | --- |
| 차량 질량 | 초기 1,800 kg. 데모 차체 1,741.9 kg, 앞/뒤 휠 각 34.084/29.437 kg, 앞/뒤 캐리어 각 23.746/39.305 kg | 차체에 휠·캐리어 각 4개의 질량을 합산한 **1,995.044 kg**. 추가 탑승 하중 0 kg |
| 축거·무게중심 | 초기 축거 2.90 m, 무게중심 높이 0.55 m, 전후 50:50 가정 | 휠 좌표 차(3.876−0.986)로 **2.890 m**. 부품 위치를 질량으로 가중평균해 **앞차축에서 1.445091 m**, **높이 0.629792 m** |
| 휠 관성 | 초기 1.4 kg·m². 데모 회전축 관성은 전륜 2.392, 후륜 2.271 kg·m² | 좌우 포함 4륜 평균 **2.3315 kg·m²/휠** |
| 타이어 반경 | 데모 타이어 255/35 R20의 명목 반경 0.34325 m | 유효 구름반경 **0.320 m**는 이전 모델 값을 유지했다. 해당 값의 주행 데이터 산출 기록은 확인되지 않았다. |
| 구동계 | `GenRear`, 후륜 모터 1개, 감속비 9.1, 차동기어 전달효율 1.0 | 데모 값 적용. 전륜 회생토크는 0이고 후륜 좌우는 한 모터의 토크를 균등하게 나눈다. |
| 마찰 액추에이터·회생 한도 | 데모 브레이크 유형 `Hyd 1` | A는 유압 기준 응답(지연 40 ms, 가압/해제 시정수 60/35 ms), B는 EMB로 구성했다. 회생 상한 650 N·m/후륜, 충전 상한 20 kW, 등가 배터리 21 kWh는 프로젝트 설정이다. |

</div>

CarMaker에서 직접 읽은 항목, 차체와 휠을 합산해 유도한 항목, 연구용 가정과 제어기 설정을 파라미터 주석에 표시했다. 이 차량 데이터는 CarMaker 데모의 모델 값이다. [최종 모델 파라미터](MATLAB-Simulink/02-Full-Car/brake_compare_parameters.m)

<p align="center"><a href="presentation/figures/carmaker-model-y.png"><img src="presentation/figures/carmaker-model-y.png" width="425" alt="CarMaker의 Tesla Model Y 데모 차량 선택 화면"></a></p>

### 원본 필드를 따라가는 방법

<div align="center">

| 계산 | Excel에서 확인할 원본 | 사용 방법 |
| --- | --- | --- |
| 질량과 무게중심 | `Vehicle_Body`의 `Body.mass`(121행), `Body.pos`(123행), 26–47행의 휠·캐리어 질량과 `Tire_Wheel`의 위치 | $x_\mathrm{CG}=\sum m_i x_i/\sum m_i$, $z_\mathrm{CG}=\sum m_i z_i/\sum m_i$. 앞축까지 거리는 앞축 $x$좌표에서 $x_\mathrm{CG}$를 빼서 구했다. |
| 축거와 휠 관성 | `Tire_Wheel`의 `Wheel.fl.pos`(40행), `Wheel.rl.pos`(46행), `Wheel.*.I`(39·42·45·48행) | 좌우가 대칭이므로 앞뒤 하나씩의 $x$좌표 차로 축거를 잡고, 네 바퀴 $I_{yy}$를 평균했다. |
| 구동 방식과 감속비 | `Powertrain`의 `PowerTrain.nMotor`(374행), `PowerTrain.DL.Kind`(383행), `PowerTrain.DL.RDiff.Eta` 및 `.i`(386·387행) | 후륜 모터 1개, 차동기어 효율 1.0, 감속비 9.1을 그대로 적용했다. |

</div>

행 번호는 원본 CarMaker 차량 데이터 파일 안의 줄 번호다. Excel의 `Raw_Data`와 `All_Parameters`에서 같은 키를 찾으면 값과 원본 위치를 함께 확인할 수 있다. 구름반경, 타이어 마찰곡선, 배터리 용량, 충전 상한, 응답 시정수와 ABS 제어 게인은 Simulink의 가정·설정 항목으로 기록했다. [파라미터 파일](MATLAB-Simulink/02-Full-Car/brake_compare_parameters.m)

### Excel에서 MATLAB 값으로 옮기는 예

**전체 질량**은 차체 질량에 전·후 휠과 캐리어 질량을 좌우 한 쌍씩 더했다. 값의 단위는 kg이다.

$$
m=1741.9+2(34.084+29.437+23.746+39.305)=1995.044.
$$

MATLAB에서는 이 값의 ¼인 498.761 kg을 `P.m_q`에 두고, 4륜 전체 질량은 `P.mass`로 다시 환산한다. 축거는 앞뒤 휠의 종방향 좌표인 3.876 m와 0.986 m의 차로 정했고, 무게중심은 질량을 가중치로 사용했다. 이렇게 구한 질량, 축거, 무게중심 높이는 [Full Car의 하중이동 계산](Simulink_02_Full_Car_Analysis.md#1-full-car로-확장하고-기준-차량을-정한-과정)에 직접 들어간다.

타이어 규격의 20인치 림 반경에 255 mm의 35%인 측벽 높이를 더하면 **명목 반경 0.34325 m**다. MATLAB의 **유효 구름반경 0.320 m**는 휠 각속도와 차속 사이의 환산에 사용한 초기 모델 값이다. 같은 항목으로 두 값을 바꿔 쓰면 계산되는 원주속도와 슬립률도 바뀌므로, 데이터 원본 표기와 해석 모델에서 쓴 값을 나눠 기록했다.

## CarMaker에서 주행을 재생한 방법

실시간 연동이 원활하지 않아 파일 기반 리플레이로 전환했다. Simulink에서 구한 종방향 위치·속도·가속도를 0.01 s 간격으로 보간해 TXT로 내보내고, CarMaker에서 위치 이력을 불러 두 차량의 감속과 정차 위치를 나란히 재생했다. 영상 조건은 **60 km/h, 목표 감속도 4.0 m/s², 노면 μ=0.9 및 0.3**이다. 정량 결과표의 저마찰 조건은 μ=0.2다. 제출 폴더에서 확인한 CarMaker 자료는 차량 파라미터 Excel과 영상 두 개다. [고마찰 영상](CarMaker/mu09_Visualization.mp4) · [저마찰 영상](CarMaker/mu03_Visualization.mp4)

### 무엇을 보고 비교하나

1. Simulink의 A/B 결과에서 각각의 종방향 위치 $s_A(t)$, $s_B(t)$를 같은 시간 간격으로 정렬한다. 재생 준비에서 두 차량의 시작 위치와 제동 시작점을 맞추면 영상의 위치 차이가 감속 응답의 차이로 읽힌다.
2. 영상에서는 두 차량의 **감속이 시작되는 시점**, 주행 중 **상대 위치 차이**, **첫 정차 위치**를 순서대로 확인한다. 고마찰 영상과 저마찰 영상은 다른 노면을 보여 주므로 같은 조건의 A/B 차이를 각각 본다.
3. 정확한 정지거리, 저크, 슬립 RMSE는 [Simulink CSV](results/Full-Car/AB_metrics.csv)에서 읽는다. 특히 영상 저마찰은 μ=0.3이고 CSV의 저마찰은 μ=0.2이므로, 영상 속 위치 차이를 CSV의 95.97 m와 83.60 m에 그대로 대응시키지 않는다.

<div align="center">

| 고마찰 · μ=0.9 | 저마찰 · μ=0.3 |
| :---: | :---: |
| <a href="CarMaker/mu09_Visualization.mp4"><img src="presentation/figures/carmaker-mu09.png" width="235" alt="고마찰에서의 CarMaker 두 차량 미리보기"></a> | <a href="CarMaker/mu03_Visualization.mp4"><img src="presentation/figures/carmaker-mu03.png" width="235" alt="저마찰에서의 CarMaker 두 차량 미리보기"></a> |

</div>
