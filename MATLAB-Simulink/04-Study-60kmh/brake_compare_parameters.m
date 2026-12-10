function P = brake_compare_parameters(varargin)
% Run parameters, or format evaluation results when called by StopFcn.
if nargin>0
    P=low_speed_report(varargin{:});
    return
end
% 사용법: 아래 시험 번호를 바꾸고 저장한 뒤 SLX의 Run을 누르세요.
P.test = 2;  % [제어·시험 설정] 시험 선택 번호 [무차원], 1 가속페달 해제 / 2 저속 전환·정차
P.sensitivity_case = 2;  % [제어·시험 설정] 유압 민감도 번호 [무차원], 1 빠름 / 2 기준 / 3 느림
% [일괄 시험 연동] run_all_cases.m이 base workspace 구조체 BC_CASE로 시험 조건만 덮어쓴다.
% 허용 필드: road_mu, low_mu_validation, blend_enabled, export_enabled, open_scope, stop_time.
% BC_CASE가 없으면(SLX의 Run 버튼) 아래 기본값을 그대로 사용한다.
bc_case = struct();
try
    if evalin('base','exist(''BC_CASE'',''var'')==1'), bc_case = evalin('base','BC_CASE'); end
catch
end
% 결과: results/실행별 폴더에 요약 CSV, 원본 MAT/CSV, 비교 그림 자동 저장.
% [강한 제동 시험] 시험 2 = 60 km/h에서 목표 감속도 4.0 m/s². 4가지 시험 일괄 실행은 run_all_cases.m.
% [공통 Blending] A/B 후륜에 동일한 2차 성형·속도 선행·마찰토크 예측 보상을 적용 (P.blend_*).
% A 파랑=유압+룰기반 ABS / B 주황=EMB+연속값 슬립 PI.
% 수식은 모두 SLX 내부 기본 블록. 외부 수식·빌드 파일 불필요.
% COMSOL 해석은 아직 포함하지 않으며, 원본 바퀴별 하중만 저장합니다.
% StoppingTime_s/StoppingDistance_m은 감속 입력 시점부터 정차까지의 값입니다.
% Scope 시간축 숫자에 상태바 Offset을 더하면 실제 시뮬레이션 시각입니다.
% 최대/RMS 저크·감속 오차는 평가 구간, 토크 오차 적분·회수량은 전체 제동 구간입니다.

%% 시험 입력 및 정차 조건
P.input_time = 1;  % [제어·시험 설정] 감속 입력 시작 시각 [s]
P.test_v0 = [50 60]/3.6;  % [제어·시험 설정] 시험별 초기 속도 [m/s], 50·60 km/h를 3.6으로 나눔 (시험 2: 기존 30 → 60 km/h)
P.test_decel = [0.8 4.0];  % [제어·시험 설정] 시험별 감속 요구 크기 [m/s²] (시험 2: 기존 1.8 → 4.0 m/s²)
P.test_duration = [24 12];  % [제어·시험 설정] 시험별 시뮬레이션 종료시각 [s]. 시험 2는 아래 노면별 값으로 대체
P.test2_duration_by_mu = [12 18];  % [제어·시험 설정] 시험 2 종료시각 [s], 고마찰(μ≥0.5) / 저마찰(μ<0.5). 정차 후 응답까지 기록
P.v0 = P.test_v0(P.test);  % [제어·시험 설정] 선택한 시험의 초기 속도 [m/s]
P.demand_decel = P.test_decel(P.test);  % [제어·시험 설정] 선택한 시험의 요구 감속도 [m/s²]
P.stop_time = P.test_duration(P.test);  % [제어·시험 설정] 선택한 시험의 실행 종료시각 [s]
P.stop_gain = 2.0;  % [제어·시험 설정] 저속 목표 감속도 상한 계수 [1/s], 속도에 곱함
P.stop_capture_v = 0.01;  % [제어·시험 설정] 완전 정차로 판정하는 속도 [m/s]
P.hold_Nm = 80;  % [제어·시험 설정] 정차 유지용 바퀴당 마찰제동 용량 [N·m]
P.jerk_limit = 4;  % [제어·시험 설정] 목표 감속도 변화율의 절댓값 상한 [m/s³]
P.reference_tau = 0.08;  % [제어·시험 설정] 감속 목표를 부드럽게 추종하는 시정수 [s]

%% 차량 질량·치수 및 하중이동
% [CarMaker 데모 기반 계산값] CarMaker의 Tesla Model Y 데모에서 추출한 값. Vehicle_Body의 Body.mass, Wheel.*.mass, WheelCarrier.*.mass [kg].
% 좌표는 원본 차량 기준계의 x(전방), z(위쪽) [m]. Vehicle_Body/Body.pos와 Tire_Wheel/Wheel.*.pos, WheelCarrier.*.pos를 같은 기준에서 합산한다.
P.m_q = 498.761;  % [CarMaker 데모 기반 계산값] 등가 ¼차량 질량 [kg]. (1741.9+2×(34.084+29.437+23.746+39.305))/4
P.mass = 4*P.m_q;  % [CarMaker 데모 기반 계산값] 전체 질량 [kg]. 차체 1개 + 휠 4개 + 캐리어 4개 = 1995.044. 추가 탑승 하중 0 kg
P.wheelbase = 2.890;  % [CarMaker 데모 기반 계산값] 축거 [m]. Tire_Wheel: Wheel.fl.pos(x) − Wheel.rl.pos(x) = 3.876 − 0.986
% 공통 기준계 (x,z) [m]: Body.pos=(2.449,0.669), 앞 휠·캐리어=(3.876,0.360), 뒤=(0.986,0.360). 각 부품 질량은 위 m_q 주석과 같다.
P.cg_to_front = 1.445091;  % [CarMaker 데모 기반 계산값] 앞차축에서 전체 무게중심까지 거리 [m]. 앞차축 x − Σ(mᵢxᵢ)/Σmᵢ
P.cg_height = 0.629792;  % [CarMaker 데모 기반 계산값] 전체 무게중심 높이 [m]. Σ(mᵢzᵢ)/Σmᵢ
P.J_w = 2.3315;  % [CarMaker 데모 기반 계산값] 바퀴당 등가 관성 [kg·m²]. Tire_Wheel: Wheel.{fl,fr,rl,rr}.I의 회전축 y 성분 평균 (2×2.392+2×2.271)/4
% Tire_Wheel / Tire.0: 255/35 R20의 명목반경 = 20×0.0254/2 + 0.255×0.35 = 0.34325 m. 규격 참고용이며 아래 값의 산출 근거는 확인되지 않았다.
P.r_w = 0.32;  % [기존 모델값·출처 미확인] 유효 구름반경 [m]. 0.320 m의 CarMaker 정속 주행 차속·휠 각속도 원본과 산출 기록 미확인.
P.g = 9.81;  % [프로젝트 가정] 중력가속도 [m/s²]. 차량 운동식에 쓰는 대표값.
P.load_transfer_tau = 0.03;  % [프로젝트 가정] 준정적 전후 하중이동 필터 시정수 [s]

%% 타이어·노면 및 ABS
% [문헌 기반 수식] Zhang, DOI 10.1177/1687814020925222, 식 (1)–(4): 차량·휠 운동과 슬립률 (v−rω)/max(v,vε). 분모 하한은 설계값.
% Choi, DOI 10.1109/TCST.2007.916308: 연속 슬립 제어 개념 참고. 아래 PI 게인은 프로젝트 비교 설정.
P.low_mu_validation = case_value(bc_case,'low_mu_validation',false);  % 시험 2 보조 검증. true에서 왼쪽 후륜만 저마찰 구간 진입.
P.road_mu = case_value(bc_case,'road_mu',0.9);  % [제어·시험 설정] 네 바퀴 균일 노면 마찰계수 [-]. 기본 0.9, 일괄 시험 0.9 / 0.2
if P.test==2
    P.stop_time = P.test2_duration_by_mu(1+(P.road_mu<0.5));  % 저마찰에서도 완전 정차와 정차 직후 응답을 기록
end
P.stop_time = case_value(bc_case,'stop_time',P.stop_time);
P.rear_patch_mu = 0.08;  % [제어·시험 설정] 보조 검증의 왼쪽 후륜 마찰계수 [-]
P.rear_patch_time_s = 2.0;  % [제어·시험 설정] 회생 중 왼쪽 후륜 저마찰 진입 시각 [s]
P.rear_patch_factor = 1;
if P.test==2 && P.low_mu_validation
    P.rear_patch_factor=P.rear_patch_mu/P.road_mu;
end
P.v_epsilon = 0.5;  % [제어·시험 설정] 슬립 계산 분모의 속도 하한 [m/s]
P.v_abs_off = 1.5;  % [제어·시험 설정] 저속 ABS 해제 기준 차속 [m/s]
P.lambda_target = 0.12;  % [제어·시험 설정] 연속 슬립 제어의 목표 제동 슬립률 [-]
P.abs_kp = 2200;  % [제어·시험 설정] 슬립 오차의 비례 게인 [N·m/단위 슬립]
P.abs_ki = 6500;  % [제어·시험 설정] 슬립 오차의 적분 게인 [N·m/(s·단위 슬립)]
P.rule_apply_rate = 3500;  % [제어·시험 설정] 룰 기반 ABS 토크 증가율 [N·m/s]
P.rule_release_rate = 16000;  % [제어·시험 설정] 룰 기반 ABS 토크 감소율의 크기 [N·m/s]
% [문헌 수치 일치 확인] Zhou, DOI 10.3390/wevj16030156, 표 1 건조 아스팔트. 기존 세 계수와 표의 숫자가 일치한다.
P.mu_c1 = 1.2801;  % [문헌 수치 일치 확인] 마찰 곡선 크기 계수 [-]
P.mu_c2 = 23.99;  % [문헌 수치 일치 확인] 작은 슬립에서 곡선 상승을 정하는 계수 [-]
P.mu_c3 = 0.52;  % [문헌 수치 일치 확인] 슬립 증가에 따른 선형 감소 계수 [-]
% [문헌 기반 수식] Zhang 식 (1)–(4)의 타이어 관계를 사용한다. 아래 피크점·정규화·부호 확장은 프로젝트에서 계산한 조회표 구성이다.
P.mu_lambda_peak = log(P.mu_c1*P.mu_c2/P.mu_c3)/P.mu_c2;  % [문헌 기반 수식] Burckhardt 곡선 미분값이 0이 되는 슬립률 [-], 위 세 계수에서 유도
P.mu_normalizer = P.mu_c1*(1-exp(-P.mu_c2*P.mu_lambda_peak))-P.mu_c3*P.mu_lambda_peak;  % [문헌 기반 수식] 최대 마찰계수로 정규화하기 위한 곡선 꼭짓값 [-]
P.tire_slip_grid = linspace(-1,1,1001);  % [제어·시험 설정] 부호 있는 슬립률 조회표 격자 [-], 1001점
s=abs(P.tire_slip_grid);  % [제어·시험 설정] 타이어 곡선 조회에 쓰는 슬립률의 절댓값 [-].
P.tire_mu=sign(P.tire_slip_grid).*(P.mu_c1*(1-exp(-P.mu_c2*s))-P.mu_c3*s)/P.mu_normalizer;  % [문헌 기반 수식] 위 Burckhardt 곡선을 최대값으로 나누고 슬립 부호를 적용한 조회표 [-]
P.rule_low = 0.10;  % [제어·시험 설정] 룰 기반 ABS 토크 증가 경계 슬립률 [-]
P.rule_high = 0.14;  % [제어·시험 설정] 룰 기반 ABS 토크 감소 경계 슬립률 [-]
P.abs_enabled = 1;  % [제어·시험 설정] ABS 사용 여부 [논리값]

%% 공통 회생제동 및 배터리
% [문헌 기반 수식] Li, DOI 10.1049/itr2.12177, 식 (11), (19): 회생토크 1차 응답과 실제 마찰토크 피드백을 이용한 배분을 참고.
P.regen_tau = 0.025;  % [프로젝트 가정] 단일모터 회생토크 응답 시정수 [s]
P.rear_motor_count = 1;  % [CarMaker 데모 직접값] 후륜 모터 수 [개]. Powertrain / PowerTrain.nMotor, PowerTrain.DL.Kind = GenRear
P.diff_ratio = 9.1;  % [CarMaker 데모 직접값] 후륜 감속비 [-]. Powertrain / PowerTrain.DL.RDiff.i
P.diff_eta = 1.0;  % [CarMaker 데모 직접값] 후륜 차동기어 전달 효율 [-]. Powertrain / PowerTrain.DL.RDiff.Eta
P.axle_regen_max = 2*650;  % [기존 모델에서 환산] 후륜 축 전체 회생토크 상한 [N·m]. 기존 바퀴당 650 × 뒤 2륜 = 1300
P.regen_eta = 0.90;  % [프로젝트 가정] 바퀴 회생 기계출력에서 배터리 측 회수전력으로의 등가 효율 [-]
P.fade_start = 1.5;  % [제어·시험 설정] 회생 허용량이 0이 되는 바퀴 원주속도 [m/s]
P.fade_end = 5;  % [제어·시험 설정] 저속 회생 제한이 풀리는 바퀴 원주속도 [m/s]
P.preview_time = 0.12;  % [제어·시험 설정] 마찰제동 선행 보상용 속도 예측 시간 [s]

%% 공통 Blending 성형 (A 유압 / B EMB 동일 적용)
% 기존 EMB 전용 성형(P.emb_*)을 A/B 공통 파라미터로 일반화. 전달함수·보상 계수는 두 모델에서 동일하다.
%   Tf_ref  = sat(T_ABS − Tr_pred, 0, Tmax)                       (Friction_residual → Positive_friction)
%   Tf_cmd  = min( Tf_ref/(τ s+1)², Tf_ref )                       (Smooth_*_apply_Nm → Honor_current_friction_limit_Nm)
%   Tf_pred = Tf_act + sat( t_lead · s/(τ_r s+1) · Tf_act, 0, ΔTmax ) (… → Predicted_*_torque_Nm)
%   Tr_cmd  = min( Tr_avail_now, max(0, T_ABS − Tf_pred) )         (Regen_residual → Positive_regen → Regen_ceiling)
% 기존 조건 'P.road_mu==0.9 && ~P.low_mu_validation'을 제거하여 μ=0.9와 0.2에서 모두 활성화한다.
P.blend_enabled = case_value(bc_case,'blend_enabled',true);  % [제어·시험 설정] 공통 Blending 성형 사용 여부 [논리값]
P.blend_tau_s = 0.05;  % [제어·시험 설정] 마찰토크 2차 저역통과 성형 시정수 [s], Gf(s)=1/(0.05s+1)²
P.blend_preview_s = 0.18;  % [제어·시험 설정] 회생 허용량 속도 선행 보상 시간 [s], v_pred=v+ax·t
P.blend_rate_filter_s = 0.010;  % [제어·시험 설정] 실제 마찰토크 변화율 추정 필터 시정수 [s], s/(0.01s+1)
P.blend_max_lead_Nm = 25;  % [제어·시험 설정] 바퀴당 마찰토크 예측 보상 상한 [N·m]
% 회생모터 응답 시정수 P.regen_tau = 0.025 s(위 정의)를 예측 보상 시간으로도 사용: ΔTf = sat(0.025·dTf_est, 0, 25)
P.blend_active = P.blend_enabled && P.test==2;  % 시험 2(강한 제동)에서 A/B 모두 활성. 시험 1은 기존 기준 제어를 재현
P.blend_preview_active_s = P.preview_time;  % 비활성 시 기존 선행 시간 0.12 s
P.blend_regen_lead_active_s = double(P.blend_active)*P.regen_tau;  % [s] 비활성 시 0 → Tf_pred = Tf_act
if P.blend_active
    P.blend_preview_active_s = P.blend_preview_s;
end
P.battery_voltage = 350;  % [프로젝트 가정] 등가 배터리 에너지 계산에 쓰는 팩 전압 [V]
P.battery_Ah = 60;  % [프로젝트 가정] 기준 팩 전하 용량 [Ah]
P.soc0 = 0.50;  % [제어·시험 설정] 시험 초기 충전율 [0~1]
P.soc_max = 0.95;  % [제어·시험 설정] 회생 허용량이 0이 되는 충전율 [0~1]
P.charge_W = 20000;  % [프로젝트 가정] 팩 전체 충전 허용전력 [W]. A/B 공통 가정 20 kW
P.soc_taper = 0.02;  % [제어·시험 설정] 회생 한도를 점차 줄이는 SOC 구간 폭 [-], 0.02 = 2%p
P.battery_energy_J = P.battery_voltage*P.battery_Ah*3600;  % [프로젝트 가정 기반 계산값] 등가 팩 에너지 [J]. 가정한 350 V × 60 Ah × 3600 = 75,600,000 J.
P.axle_regen_slew = 2*4000;  % [기존 모델에서 환산] 후륜 축 전체 회생토크 변화율 [N·m/s]. 기존 바퀴당 4000 × 뒤 2륜 = 8000
P.traction_reserve = 0.85;  % [제어·시험 설정] 후륜 접지 한도 중 제동 배분에 허용하는 비율 [-]

%% EMB 및 공통 마찰부
% [문헌 기반 수식] Park, DOI 10.7467/KSAE.2016.24.3.365, 식 (8), (9), (13): 모터 회전·스크루 이동·접촉 후 압착력 관계.
% 구현: x=αθ, δ=max(0,x−gap), Fc=k1·δ+k2·δ². 접촉 다항식의 계수는 프로젝트 가정.
P.emb_Kt = 0.10;  % [프로젝트 가정] EMB 모터 전류당 토크 [N·m/A]
P.emb_J = 4e-5;  % [프로젝트 가정] EMB 모터 회전자 관성 [kg·m²]
P.emb_N = 20;  % [프로젝트 가정] EMB 감속기 기어비 [-]
P.emb_lead = 0.002;  % [프로젝트 가정] 스크루 1회전당 축방향 이동거리 [m], 2 mm
P.emb_alpha = P.emb_lead/(2*pi*P.emb_N);  % [프로젝트 가정 기반 계산값] 회전각당 스크루 이동거리 [m/rad]. 가정한 리드/(2π×감속비); 전달 관계의 문헌 근거는 위 Park 주석 참조.
P.emb_gap = 0.00025;  % [프로젝트 가정] 패드가 접촉하기 전 초기 간극 [m], 0.25 mm
P.emb_k1 = 18e6;  % [프로젝트 가정] 접촉 압축변위의 선형 강성 [N/m]
P.emb_k2 = 8e9;  % [프로젝트 가정] 접촉 압축변위의 2차 강성 [N/m²]
P.emb_Fmax = 16000;  % [프로젝트 가정] 한쪽 패드 면 기준 최대 압착력 [N]
P.pad_mu = 0.38;  % [프로젝트 가정] 패드–디스크 마찰계수 [-]
P.pad_radius = 0.125;  % [프로젝트 가정] 디스크의 유효 마찰반경 [m]
P.emb_torque_per_force = 2*P.pad_mu*P.pad_radius;  % [프로젝트 가정 기반 계산값] 한 면 압착력당 양면 디스크 토크 [N·m/N]. 2×마찰계수×유효반경 = 0.095.
P.emb_Tmax = P.emb_torque_per_force*P.emb_Fmax;  % [프로젝트 가정 기반 계산값] 바퀴당 최대 마찰토크 [N·m]. 0.095 N·m/N × 16,000 N = 1,520 N·m.
P.emb_current_tau = 0.002;  % [프로젝트 가정] EMB 전류 응답 시정수 [s]
P.emb_Imax = 12;  % [프로젝트 가정] EMB 모터 전류 절댓값 상한 [A]
P.emb_speed_max = 300;  % [프로젝트 가정] EMB 회전자 각속도 절댓값 상한 [rad/s]
P.emb_friction = 0.025;  % [프로젝트 가정] EMB 회전자 쿨롱 마찰토크 크기 [N·m]
P.emb_viscous = 0.00015;  % [프로젝트 가정] 회전자 점성마찰 계수 [N·m·s/rad]
P.emb_friction_speed = 2;  % [프로젝트 가정] 쿨롱 마찰 부호를 매끄럽게 전환하는 각속도 척도 [rad/s]
P.emb_position_kp = 30;  % [제어·시험 설정] 위치 오차 → 속도 지령 비례 게인 [1/s]
P.emb_force_kp = 0.015;  % [제어·시험 설정] 압착력 오차 → 속도 지령 비례 게인 [(rad/s)/N]
P.emb_speed_kp = 0.04;  % [제어·시험 설정] 속도 오차 → 전류 지령 비례 게인 [A/(rad/s)]
P.emb_speed_ki = 1.5;  % [제어·시험 설정] 속도 오차 → 전류 지령 적분 게인 [A/rad]
P.emb_copper_R = 0.2;  % [프로젝트 가정] EMB 모터 등가 권선저항 [Ω]
P.emb_drive_eta = 0.85;  % [프로젝트 가정] EMB 구동계 효율 [-]
% [프로젝트 가정 기반 계산값] 가정한 2차 접촉곡선에서 최대 압착력에 도달하는 압축변위 [m].
delta_max = 2*P.emb_Fmax/(P.emb_k1+sqrt(P.emb_k1^2+4*P.emb_k2*P.emb_Fmax));
P.contact_delta = linspace(0,delta_max,101);  % [프로젝트 가정 기반 계산값] 패드 압축변위 격자 [m]. 0부터 가정한 최대 압착력에 대응하는 delta_max까지 101점.
P.contact_force = P.emb_k1*P.contact_delta+P.emb_k2*P.contact_delta.^2;  % [프로젝트 가정 기반 계산값] 한 면 압착력 조회표 [N]. 가정한 k1·δ + k2·δ²를 압축변위 격자에서 계산.
P.emb_theta_max = (P.emb_gap+delta_max)/P.emb_alpha;  % [프로젝트 가정 기반 계산값] EMB 모터 회전각 상한 [rad]. (초기 간극 + 최대 압축변위)/회전각당 스크루 이동거리.

%% 유압 브레이크
P.hydraulic.delay_range = [0.015 0.04 0.08];  % [프로젝트 가정] 재접촉 대기시간 후보 [s], 빠름·기준·느림 순
P.hydraulic.apply_range = [0.025 0.06 0.12];  % [프로젝트 가정] 가압 시정수 후보 [s]
P.hydraulic.release_range = [0.015 0.035 0.07];  % [프로젝트 가정] 감압 시정수 후보 [s]
P.hydraulic.apply_rate_range = [250 150 80]*1e6;  % [프로젝트 가정] 압력 증가율 한계 후보 [Pa/s]
P.hydraulic.release_rate_range = [350 220 120]*1e6;  % [프로젝트 가정] 압력 감소율 한계 후보 [Pa/s]
k=P.sensitivity_case;  % [제어·시험 설정] 유압 후보 배열에서 시험 조건을 고르는 인덱스 [-].
P.hydraulic.delay=P.hydraulic.delay_range(k);  % [프로젝트 가정] 선택된 패드 재접촉 지연 [s]
P.hydraulic.tau_apply=P.hydraulic.apply_range(k);  % [프로젝트 가정] 선택된 가압 시정수 [s]
P.hydraulic.tau_release=P.hydraulic.release_range(k);  % [프로젝트 가정] 선택된 감압 시정수 [s]
P.hydraulic.rate_apply=P.hydraulic.apply_rate_range(k);  % [프로젝트 가정] 선택된 압력 증가율 한계 [Pa/s]
P.hydraulic.rate_release=P.hydraulic.release_rate_range(k);  % [프로젝트 가정] 선택된 압력 감소율 한계 [Pa/s]
P.hydraulic.pmax=12e6;  % [프로젝트 가정] 실린더 최대 압력 [Pa]
P.hydraulic.area=P.emb_Fmax/P.hydraulic.pmax;  % [프로젝트 가정 기반 계산값] 등가 피스톤 면적 [m²]. 가정한 최대 한 면 압착력 16,000 N / 최대 압력 12,000,000 Pa ≈ 0.00133333 m².
P.hydraulic.contact_p=100;  % [제어·시험 설정] 접촉 유지 여부의 잔압 판정 문턱 [Pa]
P.hydraulic.contact_Nm=0.2;  % [제어·시험 설정] 재가압 요청을 판별하는 마찰토크 문턱 [N·m]

%% 시뮬레이션·평가 및 출력
% 독립 변수의 차원 단위는 SI. 결과의 시간, 토크, 에너지 단위는 아래 열 이름에 표시.
P.plant_dt = 1e-4;  % [제어·시험 설정] 차량·액추에이터 적분 간격 [s]
P.control_dt = 1e-3;  % [제어·시험 설정] 이산 제어 갱신 간격 [s]
P.log_dt = 1e-3;  % [제어·시험 설정] 표시용 신호 표본 간격 [s]
P.jerk_filter_tau = 0.03;  % [제어·시험 설정] A/B 공통 저크 미분 필터 시정수 [s]
P.export_dt=P.plant_dt;  % [제어·시험 설정] 원본 하중 저장 간격 [s], 물리 모델 적분 간격과 동일
P.scope_dt=P.log_dt;  % [제어·시험 설정] Scope 표본 간격 [s]
P.export_enabled=true;  % [제어·시험 설정] 결과 저장 사용 여부 [논리값]
P.near_stop_before_s = 0.5;  % 실제 정차 판정 전 저크 평가 시간 [s]
P.near_stop_after_s = 0.15;  % 정차 판정 직후 필터 응답을 포함하는 평가 시간 [s]
P.scope_span=[3.7 8];  % [제어·시험 설정] 시험별 Scope 표시 구간 길이 [s]
P.scope_pre_percent=5;  % [제어·시험 설정] 트리거 앞에 표시할 구간의 비율 [%]
P.jerk_comfort_limit_mps3 = 2.0; % 표시·평가용 예시 기준 [m/s^3], 제어값 P.jerk_limit과 독립
P.results_focus = 'blend'; % 저장 그림의 표시 범위. 평가 구간은 이 설정과 독립.
P.open_scope=case_value(bc_case,'open_scope',true);  % [제어·시험 설정] 선택한 비교 Scope 자동 열기 [논리값]
P.export_enabled=case_value(bc_case,'export_enabled',P.export_enabled);  % 일괄 시험에서는 run_all_cases.m이 별도 저장
P.wheels={'FL','FR','RL','RR'};  % [제어·시험 설정] 바퀴별 기록 순서 [문자열], 앞좌·앞우·뒤좌·뒤우
% [제어·시험 설정] 원본 기록 열 이름과 바퀴별 신호군 [문자열]. 접미사는 물리 단위이며 slip·ABSactive·standstill은 무차원이다.
P.columns={'v_mps','accel_raw_mps2','dref_mps2','jerk_filtered_mps3', ...
 'distance_m','recovered_Wh','Trequest_Nm','Tactual_Nm','Terror_Nm'};
groups={'Tfriction_Nm','Tregen_Nm','Fclamp_N','Fcommand_N','pressure_Pa', ...
 'current_A','omega_radps','slip','ABSactive','auxiliary_W','Trequest_wheel_Nm'};
for i=1:numel(groups)
 for j=1:4, P.columns{end+1}=[groups{i} '_' P.wheels{j}]; end
end
P.columns{end+1}='standstill';
P.scope_focus_start=[max(P.input_time-0.2,0) 1.5];  % [제어·시험 설정] 시험별 초기 표시 시작시각 [s]
P.scope_focus_end=[P.input_time+3.5 P.stop_time];  % [제어·시험 설정] 시험별 초기 표시 종료시각 [s]

%% 출처 및 입력 점검
% CarMaker 원본: Data/Vehicle/Demo_Tesla_Y_Custom → Demo_Tesla_Y_Custom_Parameters.xlsx (Vehicle_Body, Tire_Wheel, Powertrain, Raw_Data).
% Zhang 2020 — DOI 10.1177/1687814020925222, 식 (1)–(4). Zhou 2025 — DOI 10.3390/wevj16030156, 표 1.
% Choi 2008 — DOI 10.1109/TCST.2007.916308, 연속 슬립 제어 개념. Park와 Li DOI는 바로 아래에 기록.
% [출처 목록] 아래 문자열은 문헌 식·공식 블록 설명·가정값 기록용 메타데이터다 (단위 없음).
P.source.Park='10.7467/KSAE.2016.24.3.365; EMB structure eqs8,9,13';
P.source.Li='10.1049/itr2.12177; response structure eqs11,19';
P.source.MathWorks='https://www.mathworks.com/help/sdl/ref/discbrake.html';
P.source.assumptions='Vehicle values derived from CarMaker Demo_Tesla_Y_Custom. Unverified hardware and test/controller settings are assumptions.';
assert(isscalar(P.jerk_comfort_limit_mps3) && isfinite(P.jerk_comfort_limit_mps3) && P.jerk_comfort_limit_mps3>0);
assert(ismember(P.results_focus,{'blend','full'}));
assert(ismember(P.test,[1 2]) && ismember(k,1:3));
assert(P.hydraulic.pmax>0 && P.control_dt>=P.plant_dt);
assert(P.blend_tau_s>0 && P.blend_rate_filter_s>0 && P.blend_max_lead_Nm>=0 && P.blend_preview_s>=0);
assert(isscalar(P.road_mu) && P.road_mu>0 && isfinite(P.stop_time) && P.stop_time>P.input_time);
end

function v = case_value(bc_case,name,default)
% BC_CASE에 해당 필드가 있으면 그 값을, 없으면 기본값을 사용한다.
if isstruct(bc_case) && isfield(bc_case,name)
    v = bc_case.(name);
else
    v = default;
end
end

function report = low_speed_report(P,A_log,B_log,logsout,folder)
% 시험 2 평가. 차량 및 제어기의 물리 모델은 SLX에 있다.
labels = ["A hydraulic + rule ABS"; "B EMB + slip PI"];
runs = {A_log,B_log};
regions = ["Blend","Whole_braking","Near_stop"];
names = {'Start_s','End_s','StartVehicle_kmh','EndVehicle_kmh','StartRearMin_mps','EndRearMin_mps', ...
    'MaxAbsJerk_mps3','RMSJerk_mps3','DecelRMSE_mps2','TorqueDeficit_Nms','TorqueExcess_Nms', ...
    'Recovered_Wh','FrictionTotal_J','ABSactive_s'};
metric = nan(6,numel(names));
peak = nan(6,11);
energy = nan(10,2);
trace = cell(2,1);
plotTimes = nan(2,2);
for k = 1:2
    t = runs{k}.Time;
    y = runs{k}.Data;
    rearMin = P.r_w*min(y(:,36:37),[],2);
    regen = sum(y(:,14:17),2);
    friction = sum(y(:,10:13),2);
    pFriction = abs(y(:,10:13).*y(:,34:37));
    iOn = find(t>=P.input_time,1);
    iStop = find(y(:,54)>0.5 & t>=P.input_time,1);
    iLast = numel(t);
    if ~isempty(iStop), iLast = iStop; end
    iStart = find(t>=P.input_time & rearMin<=P.fade_end,1);
    iEnd = find(t>=P.input_time & rearMin<=P.fade_start,1);
    windows = {[],iOn:iLast,[]};
    if ~isempty(iStart) && ~isempty(iEnd) && iEnd>iStart
        windows{1} = iStart:iEnd;
        plotTimes(k,1) = t(iStart);
    end
    if ~isempty(iStop)
        windows{3} = find(t>=max(P.input_time,t(iStop)-P.near_stop_before_s) & ...
            t<=t(iStop)+P.near_stop_after_s);
    end
    plotTimes(k,2) = t(iLast);
    for w = 1:3
        ix = windows{w};
        if numel(ix)<2, continue; end
        a = ix(1);
        b = ix(end);
        tw = t(ix);
        jerk = y(ix,4);
        err = y(ix,9);
        decelError = -y(ix,2)-y(ix,3);
        dt = tw(end)-tw(1);
        e = trapz(tw,pFriction(ix,:),1);
        row = (k-1)*3+w;
        metric(row,:) = [t(a),t(b),3.6*y(a,1),3.6*y(b,1),rearMin(a),rearMin(b), ...
            max(abs(jerk)),sqrt(trapz(tw,jerk.^2)/dt),sqrt(trapz(tw,decelError.^2)/dt), ...
            trapz(tw,max(-err,0)),trapz(tw,max(err,0)),y(b,6)-y(a,6),sum(e), ...
            trapz(tw,double(any(y(ix,42:45)>0.5,2)))];
        [~,p] = max(abs(jerk));
        q = ix(p);
        prev = find(t<=t(q)-0.02,1,'last');
        if isempty(prev), prev=q; end
        peak(row,:) = [t(q),3.6*y(q,1),y(q,4),regen(q),friction(q),y(q,7),y(q,8),y(q,9), ...
            regen(q)-regen(prev),friction(q)-friction(prev),any(y(q,42:45)>0.5)];
        if w<=2, energy((k-1)*5+(1:5),w)=[e sum(e)]'; end
    end
    prefix = char('A'+k-1);
    cmd = sample_signal(logsout,prefix+"_AxleCmd",t,'linear');
    budgetL = sample_signal(logsout,prefix+"_RL_Budget",t,'previous');
    budgetR = sample_signal(logsout,prefix+"_RR_Budget",t,'previous');
    fCmd = sample_signal(logsout,prefix+"_FrictionCmd",t,'linear');
    preview = sample_signal(logsout,prefix+"_SharedPreview",t,'linear');
    trace{k} = array2table([t y(:,1)*3.6 rearMin y(:,38:41) y(:,42:45) budgetL budgetR ...
        cmd regen preview fCmd y(:,10:13)],'VariableNames', ...
        {'Time_s','Vehicle_kmh','RearMin_mps','Slip_FL','Slip_FR','Slip_RL','Slip_RR', ...
        'ABS_FL','ABS_FR','ABS_RL','ABS_RR','Budget_RL_Nm','Budget_RR_Nm', ...
        'AxleRegenCmd_Nm','AxleRegenActual_Nm','SharedPreviewPerWheel_Nm', ...
        'FrictionCmd_FL_Nm','FrictionCmd_FR_Nm','FrictionCmd_RL_Nm','FrictionCmd_RR_Nm', ...
        'FrictionActual_FL_Nm','FrictionActual_FR_Nm','FrictionActual_RL_Nm','FrictionActual_RR_Nm'});
end
rowModel = repelem(labels,3);
rowRegion = repmat(regions',2,1);
report.Summary = [table(rowModel,rowRegion,'VariableNames',{'Model','Window'}),array2table(metric,'VariableNames',names)];
report.Peaks = [table(rowModel,rowRegion,'VariableNames',{'Model','Window'}),array2table(peak,'VariableNames', ...
    {'PeakTime_s','Vehicle_kmh','SignedJerk_mps3','RegenActual_Nm','FrictionActual_Nm', ...
    'TotalRequest_Nm','TotalActual_Nm','TorqueError_Nm','RegenDelta20ms_Nm','FrictionDelta20ms_Nm','ABSactive'})];
wheel = repmat(["FL";"FR";"RL";"RR";"Vehicle_total"],2,1);
model = repelem(labels,5);
report.FrictionEnergy = table(model,wheel,energy(:,1),energy(:,2),'VariableNames',{'Model','Wheel','Blend_J','WholeBraking_J'});
report.Traces = trace;
fprintf('\nLow-speed transition | rear wheel peripheral speed %.2f to %.2f m/s | road mu=%.3f\n',P.fade_end,P.fade_start,P.road_mu);
disp(report.Summary([1 2 3 4 5 6],:));
disp(report.Peaks([1 3 4 6],:));
disp(report.FrictionEnergy);
if ~isempty(folder)
    writetable(report.Summary,fullfile(folder,'AB_transition_summary.csv'));
    writetable(report.Peaks,fullfile(folder,'AB_jerk_peaks.csv'));
    writetable(report.FrictionEnergy,fullfile(folder,'AB_friction_energy.csv'));
    for k=1:2
        writetable(trace{k},fullfile(folder,[char('A'+k-1) '_blend_ABS_trace.csv']));
    end
end
if P.open_scope || ~isempty(folder)
    plot_transition(P,runs,report,plotTimes,folder);
end
end

function x = sample_signal(logs,name,t,method)
values = logs.get(char(name)).Values;
[ts,ix] = unique(values.Time,'last');
data = reshape(values.Data,numel(values.Time),[]);
x = interp1(ts,data(ix,:),min(max(t,ts(1)),ts(end)),method);
end

function plot_transition(P,runs,report,plotTimes,folder)
tag='CAE_LowSpeedTransition';
if P.open_scope
    close(findall(groot,'Type','figure','Tag',tag));
    visibility='on';
else
    visibility='off';
end
fig=figure('Name','Low-speed transition | A hydraulic / B EMB','Tag',tag, ...
    'NumberTitle','off','Visible',visibility,'Color','w','Position',[50 50 1240 930]);
tiles=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
colors=[0 0.447 0.741;0.85 0.325 0.098];
titles={'Actual rear regeneration','Actual friction brake torque (4 wheels)', ...
    'Requested and actual combined braking torque','Longitudinal jerk (same filter)'};
units={'N m','N m','N m','m/s^3'};
axesList=gobjects(4,1);
for j=1:4
    ax=nexttile(tiles);
    axesList(j)=ax;
    hold(ax,'on');
    for k=1:2
        t=runs{k}.Time; y=runs{k}.Data;
        label=char('A'+k-1);
        switch j
            case 1, val=sum(y(:,14:17),2);
            case 2, val=sum(y(:,10:13),2);
            case 3
                plot(ax,t,y(:,7),'--','Color',colors(k,:),'DisplayName',[label ' request']);
                val=y(:,8);
            case 4, val=y(:,4);
        end
        plot(ax,t,val,'Color',colors(k,:),'LineWidth',1.3,'DisplayName',[label ' actual']);
        row=(k-1)*3+1;
        for edge=[report.Summary.Start_s(row) report.Summary.End_s(row)]
            if isfinite(edge), xline(ax,edge,':','Color',colors(k,:),'HandleVisibility','off'); end
        end
    end
    grid(ax,'on'); ylabel(ax,units{j}); title(ax,titles{j}); legend(ax,'Location','best');
    if j<4,ax.XTickLabel=[];end
end
linkaxes(axesList,'x');
on=plotTimes(:,1); on=on(isfinite(on));
if isempty(on),first=P.input_time;else,first=max(P.input_time,min(on)-max(P.preview_time,P.blend_preview_active_s)-0.2);end
xlim(axesList(4),[first,min(runs{1}.Time(end),max(plotTimes(:,2))+P.near_stop_after_s)]);
xlabel(axesList(4),'Simulation time [s]');
title(tiles,sprintf('Low-speed handoff | road mu %.2f | dotted: A/B fade boundaries',P.road_mu));
if ~isempty(folder),exportgraphics(fig,fullfile(folder,'AB_low_speed_transition.png'),'Resolution',140);end
if ~P.open_scope, close(fig); end
end
