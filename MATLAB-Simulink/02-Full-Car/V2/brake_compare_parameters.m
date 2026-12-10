function P = brake_compare_parameters()
% 사용법: 아래 시험 번호를 바꾸고 저장한 뒤 SLX의 Run을 누르세요.
P.test = 1;                  % 1: 가속페달 해제 / 2: 저속 전환·정차
P.sensitivity_case = 2;      % 유압 응답: 1 빠름 / 2 기준 / 3 느림
% 결과: results/실행별 폴더에 요약 CSV, 원본 MAT/CSV, 비교 그림 자동 저장.
% A 파랑=유압+룰기반 ABS / B 주황=EMB+연속값 슬립 PI.
% 수식은 모두 SLX 내부 기본 블록. 외부 수식·빌드 파일 불필요.
% COMSOL 해석은 아직 포함하지 않으며, 원본 바퀴별 하중만 저장합니다.
% StoppingTime_s/StoppingDistance_m은 감속 입력 시점부터 정차까지의 값입니다.
% Scope 시간축 숫자에 상태바 Offset을 더하면 실제 시뮬레이션 시각입니다.
% 최대/RMS 저크·감속 오차는 평가 구간, 토크 오차 적분·회수량은 전체 제동 구간입니다.
% CAE rear-regenerative brake comparison. All dimensional quantities are SI.
% CHANGE THIS FILE, SAVE IT, THEN PRESS RUN IN CAE_RearBrakeCompare.slx.
% SOURCE vs ASSUMPTION: hardware numbers below are illustrative assumptions.
% Park 2016 DOI 10.7467/KSAE.2016.24.3.365: EMB equations, NOT hardware values.
% Li 2022 DOI 10.1049/itr2.12177 eqs 11,19: response/delay model structure.
% Choi 2008 DOI 10.1109/TCST.2007.916308: continuous slip concept;
% our incremental PI is a project design, not a reproduction of that paper.
% MathWorks Disc Brake: pressure-area-force-friction torque convention.
% The inherited baseline block below is retained for traceable EMB constants.

% First research model. SI units. Hardware values are illustrative assumptions.
% Park et al. 2016, DOI 10.7467/KSAE.2016.24.3.365, equations 8,9,13.
% Zhang et al. 2020, DOI 10.1177/1687814020925222, equations 1-4.
% Li et al. 2022, DOI 10.1049/itr2.12177, equation 11.
P.plant_dt = 1e-4;
P.control_dt = 1e-3;
P.log_dt = 1e-3;
P.m_q = 450;
P.J_w = 1.4;
P.r_w = 0.32;
P.g = 9.81;
P.v_epsilon = 0.5;
P.v_abs_off = 1.5;
P.jerk_limit = 4;
P.reference_tau = 0.08;
P.lambda_target = 0.12;
P.abs_kp = 2200;
P.abs_ki = 6500;
P.rule_apply_rate = 3500;
P.rule_release_rate = 16000;
P.mu_c1 = 1.2801;
P.mu_c2 = 23.99;
P.mu_c3 = 0.52;
P.mu_lambda_peak = log(P.mu_c1*P.mu_c2/P.mu_c3)/P.mu_c2;
P.mu_normalizer = P.mu_c1*(1-exp(-P.mu_c2*P.mu_lambda_peak))-P.mu_c3*P.mu_lambda_peak;
P.regen_tau = 0.025;
P.regen_max = 650;              % Wheel-side torque allocated to this corner
P.regen_eta = 0.90;
P.fade_start = 1.5;             % Wheel peripheral speed in m/s
P.fade_end = 5;
P.preview_time = 0.12;          % Causal low-speed extrapolation only
P.battery_voltage = 350;
P.battery_Ah = 60;
P.soc0 = 0.50;
P.soc_max = 0.95;
P.emb_Kt = 0.10;
P.emb_J = 4e-5;
P.emb_N = 20;
P.emb_lead = 0.002;
P.emb_alpha = P.emb_lead/(2*pi*P.emb_N);
P.emb_gap = 0.00025;
P.emb_k1 = 18e6;
P.emb_k2 = 8e9;
P.emb_Fmax = 16000;
P.pad_mu = 0.38;
P.pad_radius = 0.125;
P.emb_torque_per_force = 2*P.pad_mu*P.pad_radius;
P.emb_Tmax = P.emb_torque_per_force*P.emb_Fmax;
P.emb_current_tau = 0.002;
P.emb_Imax = 12;
P.emb_speed_max = 300;
P.emb_friction = 0.025;
P.emb_viscous = 0.00015;
P.emb_friction_speed = 2;
P.emb_position_kp = 30;
P.emb_force_kp = 0.015;
P.emb_speed_kp = 0.04;
P.emb_speed_ki = 1.5;
P.emb_copper_R = 0.2;
P.emb_drive_eta = 0.85;
delta_max = 2*P.emb_Fmax/(P.emb_k1+sqrt(P.emb_k1^2+4*P.emb_k2*P.emb_Fmax));
P.contact_delta = linspace(0,delta_max,101);
P.contact_force = P.emb_k1*P.contact_delta+P.emb_k2*P.contact_delta.^2;
P.emb_theta_max = (P.emb_gap+delta_max)/P.emb_alpha;


%% USER TEST SELECTION / ASSUMED DESIGN SETTINGS
P.mass = 4*P.m_q;            % DERIVED kg
P.wheelbase = 2.90;          % ASSUMED m
P.cg_to_front = 1.45;        % ASSUMED m, symmetric static load
P.cg_height = 0.55;          % ASSUMED m
P.load_transfer_tau = 0.03;  % ASSUMED s, quasi-static load filter, no pitch DOF
P.road_mu = 0.9;             % ASSUMED peak tyre-road coefficient
P.input_time = 1;            % ASSUMED s, event time (not a prescribed stop time)
P.test_v0 = [50 30]/3.6;     % ASSUMED m/s
P.test_decel = [0.8 1.8];    % ASSUMED m/s^2, positive braking magnitude
P.test_duration = [24 12];   % ASSUMED s, includes stop settling
P.v0 = P.test_v0(P.test);
P.demand_decel = P.test_decel(P.test);
P.stop_time = P.test_duration(P.test);
P.stop_gain = 2.0;          % ASSUMED 1/s, d_ref <= stop_gain*v near standstill
P.stop_capture_v = 0.01;    % ASSUMED m/s, explicit standstill capture threshold
P.hold_Nm = 80;             % ASSUMED per wheel, capacity at standstill
P.charge_W = 20000;         % ASSUMED W, WHOLE PACK shared by two rear motors
P.soc_taper = 0.02;         % ASSUMED SOC units
P.battery_energy_J = P.battery_voltage*P.battery_Ah*3600; % DERIVED
P.tire_slip_grid = linspace(-1,1,1001);
s=abs(P.tire_slip_grid);
P.tire_mu=sign(P.tire_slip_grid).*(P.mu_c1*(1-exp(-P.mu_c2*s))-P.mu_c3*s)/P.mu_normalizer;
% Burckhardt shape inherited from baseline; coefficient provenance not verified.
% mu_peak rescales the normalized curve. No universal optimum slip is claimed.
P.jerk_filter_tau = 0.03;   % ASSUMED s, same derivative filter for A and B
P.regen_slew = 4000;        % ASSUMED Nm/s per rear motor
P.traction_reserve = 0.85;   % ASSUMED rear allocation ceiling vs nominal road grip
P.rule_low = 0.10;          % ASSUMED apply below / hold within / release above
P.rule_high = 0.14;
P.abs_enabled = 1;
P.hydraulic.delay_range = [0.015 0.04 0.08]; % ASSUMED s, contact only on reapply
P.hydraulic.apply_range = [0.025 0.06 0.12]; % ASSUMED s, not universal values
P.hydraulic.release_range = [0.015 0.035 0.07]; % ASSUMED s
P.hydraulic.apply_rate_range = [250 150 80]*1e6; % ASSUMED Pa/s
P.hydraulic.release_rate_range = [350 220 120]*1e6; % ASSUMED Pa/s
k=P.sensitivity_case;
P.hydraulic.delay=P.hydraulic.delay_range(k);
P.hydraulic.tau_apply=P.hydraulic.apply_range(k);
P.hydraulic.tau_release=P.hydraulic.release_range(k);
P.hydraulic.rate_apply=P.hydraulic.apply_rate_range(k);
P.hydraulic.rate_release=P.hydraulic.release_rate_range(k);
P.hydraulic.pmax=12e6;       % ASSUMED Pa
P.hydraulic.area=P.emb_Fmax/P.hydraulic.pmax; % DERIVED m^2, equal max capacity
P.hydraulic.contact_p=100;   % ASSUMED Pa, release detection tolerance
P.hydraulic.contact_Nm=0.2;  % ASSUMED Nm, reapply detection tolerance
P.export_dt=P.plant_dt;      % RAW load history interval, no comfort smoothing
P.scope_dt=P.log_dt;
P.export_enabled=true;
P.scope_span=[3.7 8];       % s, Scope acquisition window; original logs remain full length
P.scope_pre_percent=5;      % percent before display trigger
P.open_scope=true;
P.wheels={'FL','FR','RL','RR'};
P.columns={'v_mps','accel_raw_mps2','dref_mps2','jerk_filtered_mps3', ...
 'distance_m','recovered_Wh','Trequest_Nm','Tactual_Nm','Terror_Nm'};
groups={'Tfriction_Nm','Tregen_Nm','Fclamp_N','Fcommand_N','pressure_Pa', ...
 'current_A','omega_radps','slip','ABSactive','auxiliary_W','Trequest_wheel_Nm'};
for i=1:numel(groups)
 for j=1:4, P.columns{end+1}=[groups{i} '_' P.wheels{j}]; end
end
P.columns{end+1}='standstill';
P.source.Park='10.7467/KSAE.2016.24.3.365; EMB structure eqs8,9,13';
P.source.Li='10.1049/itr2.12177; response structure eqs11,19';
P.source.MathWorks='https://www.mathworks.com/help/sdl/ref/discbrake.html';
P.source.assumptions='All unverified hardware, gains, delays and test values explicitly assumed.';
P.scope_focus_start=[max(P.input_time-0.2,0) 1.5]; % initial view; stop callback refines test2
P.scope_focus_end=[P.input_time+3.5 P.stop_time];
assert(ismember(P.test,[1 2]) && ismember(k,1:3));
assert(P.hydraulic.pmax>0 && P.control_dt>=P.plant_dt);
end
