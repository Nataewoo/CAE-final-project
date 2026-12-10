# Reference | 출처와 적용 범위

[프로젝트 README](README.md) · [학술 논문](#papers) · [소프트웨어 공식 문서](#manuals) · [기술 블로그](#blogs) · [발표자료와 결과 데이터](#course) · [그림·사진·영상](#visuals)

<a name="papers"></a>

## 학술 논문

<div align="center">

| 문헌 | BrakeThru에서 참고한 부분 |
| :--- | :--- |
| <a name="paper-zhang"></a> Zhang, J., Zhou, S., & Zhao, J. (2020). *Nonlinear robust wheel slip rate tracking control for autonomous vehicle with actuator dynamics*. Advances in Mechanical Engineering, 12(6). [DOI](https://doi.org/10.1177/1687814020925222) | 식 (1)–(4)의 차량·휠 운동 및 제동 슬립 관계를 One Wheel의 시작점으로 삼았다. Full Car에서는 휠별 하중이동과 후륜 회생을 연결했다. |
| <a name="paper-park"></a> Park, G., Choi, S., & Hyun, D. (2016). *Development of Clamping Force Estimation Algorithm and Clamp-force Sensor Calibration on Electromechanical Brake Systems*. Transactions of KSAE, 24(3), 365–371. [DOI](https://doi.org/10.7467/KSAE.2016.24.3.365) | 식 (8), (9), (13)의 모터 회전, 스크루 전달, 패드 접촉 후 압착력 모델을 참고했다. 강성과 모터·서보 수치는 프로젝트 모델에 정의했다. |
| <a name="paper-li"></a> Li, W., Li, H., Huang, Z., Liu, J., Dang, S., & Du, H. (2022). *A new braking torque distribution strategy based on braking actuator characteristics and a command signal for a blended braking system*. IET Intelligent Transport Systems, 16(6), 825–841. [DOI](https://doi.org/10.1049/itr2.12177) | 식 (11)의 회생모터 1차 응답과 식 (19)의 마찰 액추에이터 지연을 고려한 토크 배분을 참고했다. 저속 선행 시간과 성형 필터는 비교 모델의 설정이다. |
| <a name="paper-pretagostini"></a> Pretagostini, F., Ferranti, L., Berardo, G., Ivanov, V., & Shyrokau, B. (2020). *Survey on Wheel Slip Control Design Strategies, Evaluation and Application to Antilock Braking Systems*. IEEE Access, 8, 10951–10970. [DOI](https://doi.org/10.1109/ACCESS.2020.2965644) | 제동 액추에이터가 구현할 수 있는 토크 조절 방식과 휠 슬립 제어 전략을 비교할 때 참고했다. |
| <a name="paper-choi"></a> Choi, S. B. (2008). *Antilock Brake System With a Continuous Wheel Slip Control to Maximize the Braking Performance and the Ride Quality*. IEEE Transactions on Control Systems Technology, 16(5), 996–1003. [DOI](https://doi.org/10.1109/TCST.2007.916308) | 각 휠의 슬립을 목표값으로 추종시키는 피드백 개념을 참고했다. 목표 슬립률 0.12, 1 ms 주기와 PI 게인은 프로젝트 파라미터에 기록했다. |
| <a name="paper-zhou"></a> Zhou, H. et al. (2025). *Anti-Lock Braking System Performance Optimization Based on Fitted-Curve Road-Surface Recognition and Sliding-Mode Variable-Structure Control*. World Electric Vehicle Journal, 16(3), 156. [논문](https://www.mdpi.com/2032-6653/16/3/156) | Table 1의 건조 아스팔트 Burckhardt 계수 $(1.2801, 23.99, 0.52)$와 모델 계수를 대조했다. README의 마찰곡선은 이 계수와 프로젝트의 노면별 피크값으로 계산해 그렸다. |
| <a name="paper-archard"></a> Archard, J. F. (1953). *Contact and Rubbing of Flat Surfaces*. Journal of Applied Physics, 24(8), 981–988. [DOI](https://doi.org/10.1063/1.1721448) | 압착력과 접촉면 이동거리의 적분으로 같은 재료를 쓰는 A/B의 상대 마모를 비교하는 데 사용했다. |

</div>

<a name="manuals"></a>

## 소프트웨어 공식 문서와 예제

<div align="center">

| 자료 | BrakeThru에서 확인한 내용 |
| :--- | :--- |
| <a name="manual-abs"></a> MathWorks · [Model an Anti-Lock Braking System](https://www.mathworks.com/help/simulink/slref/modeling-an-anti-lock-braking-system.html) | 차속, 휠 원주속도와 제동 슬립률의 관계, ¼차량에서 시작하는 ABS 모델링. |
| <a name="manual-disc-brake"></a> MathWorks · [Disc Brake](https://www.mathworks.com/help/sdl/ref/discbrake.html) | 실린더 압력과 피스톤 면적을 압착력으로, 압착력에 마찰계수·반경·패드 수를 적용해 마찰토크로 바꾸는 관계. |
| <a name="manual-regen"></a> MathWorks · [Regenerative and Friction Braking Control](https://www.mathworks.com/help/sdl/ug/regenerative-friction-braking-control.html) | 차속·제동 요구·배터리 SOC에 따라 회생토크와 마찰토크를 배분하는 구성. |
| <a name="manual-vehicle"></a> MathWorks · [Vehicle Body 1DOF Longitudinal](https://www.mathworks.com/help/vdynblks/ref/vehiclebody1doflongitudinal.html) | 차체의 종방향 힘 평형과 가감속 때 앞뒤 차축 수직하중이 바뀌는 관계. |
| <a name="manual-comsol-solids"></a> COMSOL 6.4 · [Heat Transfer in Solids](https://doc.comsol.com/6.4/doc/com.comsol.help.heat/heat_introduction.02.11.html) | 고체의 열전달 지배방정식과 내장 인터페이스. |
| <a name="manual-comsol-disc"></a> COMSOL 6.4 · [Heat Generation in a Disc Brake](https://doc.comsol.com/6.4/doc/com.comsol.help.models.heat.brake_disc/brake_disc.html) | 회전 로터의 이류 모델, 패드와 디스크의 해석 형상, Table 1의 열물성. 프로젝트에 사용한 발열 이력은 Simulink의 A/B 데이터에서 계산했다. |
| <a name="manual-comsol-contact"></a> COMSOL 6.4 · [Thermal Contact](https://doc.comsol.com/6.4/doc/com.comsol.help.heat/heat_ug_ht_features.09.100.html) · [Theory for Thermal Contact](https://doc.comsol.com/6.4/doc/com.comsol.help.heat/heat_ug_theory.07.094.html) | 등가 얇은 저항층과 Charron 마찰열 분배의 설정 및 계산. |
| <a name="manual-comsol-wear"></a> COMSOL 6.4 · [Wear](https://doc.comsol.com/6.4/doc/com.comsol.help.sme/sme_ug_theory.06.093.html) | 일반화 Archard 모델의 접촉압·미끄럼 속도 관계. 이 프로젝트의 상대 마모값은 압착력과 유효 반경을 사용해 별도로 계산했다. |
| <a name="manual-carmaker"></a> IPG Automotive · [CarMaker 제품 문서](https://www.ipg-automotive.com/solutions/product-portfolio/carmaker) | 차량 데모 데이터와 가상 주행 환경의 출처. 모델에 옮긴 실제 데모 값과 원본 키는 [프로젝트 Excel](CarMaker/Demo_Tesla_Y_Custom_Parameters.xlsx)에 기록했다. |

</div>

<a name="blogs"></a>

## 기술 블로그

<div align="center">

| 자료 | BrakeThru에서 적용한 부분 |
| :--- | :--- |
| <a name="blog-comsol-weak-form"></a> COMSOL Blog · [Implementing the Weak Form in COMSOL Multiphysics](https://www.comsol.com/blogs/implementing-the-weak-form-in-comsol-multiphysics) | 시험함수를 곱하고 부분적분한 전도항, 자연경계의 열유속, `Weak Form PDE`와 `Weak Contribution`의 입력 방법을 확인했다. 20 mm 평판의 입력 조건과 41 °C 검산은 프로젝트 분석이다. |

</div>

<a name="course"></a>

## 교과목 발표자료와 프로젝트 데이터

- **2026 Fall CAE 최종 발표자료** — 미래자동차공학과 팀 BrakeThru, 김차니·나태우. 팀 소개 4–5쪽, 배경 11–16쪽, 차량 선정과 입력 19–23쪽, One Wheel 25–36쪽, Full Car·회생·결과 37–52쪽, COMSOL 54–71쪽, 리플레이 73–74쪽, 참고문헌 78–80쪽에 해당한다. [최종 PowerPoint](presentation/CAE%20Final%20Project_fin.pptx)
- **MATLAB/Simulink 프로젝트 데이터** — One Wheel 초기 시험과 Full Car Test 2 결과를 분리했다. [One Wheel 지표](results/One-Wheel/metrics.csv) · [Full Car A/B 지표](results/Full-Car/AB_metrics.csv) · [ABS·협조제동 검산](results/Full-Car/AB_interaction_checks.csv)
- **COMSOL 프로젝트 데이터** — 고마찰과 저마찰 케이스의 마찰 일·입열·온도 피크와 대표 열수지 시계열이다. [A/B 열해석 요약](results/COMSOL/Case_Summary.csv) · [A-02 온도·에너지 이력](results/COMSOL/A-02_thermal_history.csv)
- **CarMaker 프로젝트 데이터** — `Demo_Tesla_Y_Custom`을 추출한 시트와 Simulink 종방향 위치를 가져와 재생한 화면이다. [차량 파라미터 표](CarMaker/Demo_Tesla_Y_Custom_Parameters.xlsx) · [고마찰 영상](CarMaker/mu09_Visualization.mp4) · [저마찰 영상](CarMaker/mu03_Visualization.mp4)

<a name="visuals"></a>

## 그림·사진·영상 출처

<a name="visual-tesla"></a>

**Tesla Model Y RWD 사진** — LuvsMG481, *2024 Tesla Model Y RWD front.jpg*. 발표자료 19쪽에 사용한 차량 사진을 가져왔다. 표시 크기를 조정했다. [Wikimedia Commons 원본](https://commons.wikimedia.org/wiki/File:2024_Tesla_Model_Y_RWD_front.jpg) · [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) · [저장소 이미지](presentation/figures/tesla-model-y-rwd.jpg)

<div align="center">

| 문서에 실린 시각 자료 | 직접 출처 |
| :--- | :--- |
| 팀 소개의 디스크·캘리퍼 이미지와 감속 승차감 삽화 | 최종 발표자료 **4, 7쪽** 삽입 그림. 별도의 원본 저자 정보는 해당 슬라이드에서 확인되지 않는다. |
| 휠 슬립 개념도와 유압식·EMB 작동도 | 최종 발표자료 **15, 30쪽**의 설명용 도식. 슬립–마찰 곡선은 [Zhou 외의 Burckhardt 계수](#paper-zhou)와 프로젝트 파라미터로 재계산한 그림이다. |
| CarMaker 차량 화면과 주행 미리보기 | 최종 발표자료 **22, 74쪽**의 팀 작업 화면. 미리보기는 노면 μ=0.9, 0.3 영상에 각각 연결했다. |
| One Wheel, EMB, Full Car, 하중이동, 축별 배분, 후륜 모터 블록 | 최종 발표자료 **19, 27, 32, 39, 42, 85쪽**의 개념도와 MATLAB/Simulink 모델 캡처. |
| 구동모터에서 배터리로 에너지가 돌아가는 설명 그림 | 최종 발표자료 **47쪽**의 *Regenerative Energy Recovery* 설명 도식. |
| One Wheel 저마찰과 Full Car 제동·전환 그래프 | 프로젝트 MATLAB/Simulink 출력. Full Car 그래프의 시험 및 지표는 발표자료 **49–52쪽**과 같은 Test 2 결과다. |
| COMSOL 형상·스윕 메시와 디스크·패드 온도 분포 | 최종 발표자료 **61, 66쪽**의 직접 캡처와 프로젝트 COMSOL 출력. 저마찰 분포는 발표자료 **70쪽**의 A/B 케이스다. |

</div>

### 발표자료에 쓰인 제품·예제 이미지

- **유압 캘리퍼와 EMB 제품 사진** — 발표자료 18쪽에서 두 액추에이터의 외형을 소개했다. [HL Mando Caliper Brake](https://www.hlmando.com/en/solution/chassis/brake/foundation/caliper.do) · [HL Mando EMB](https://www.hlmando.com/en/solution/chassis/brake/electronic/emb.do)
- **디스크 열해석 예제 이미지** — 발표자료 19쪽의 해석 흐름 그림에 쓰인 로터 온도 분포는 COMSOL 공식 예제 Figure 4다. [COMSOL Heat Generation in a Disc Brake](#manual-comsol-disc)
- **CarMaker 제품 소개 이미지** — 발표자료 21쪽의 가상 주행 예시. 74쪽의 A/B 리플레이는 팀이 생성한 주행 영상이다. [IPG Automotive CarMaker](#manual-carmaker)
