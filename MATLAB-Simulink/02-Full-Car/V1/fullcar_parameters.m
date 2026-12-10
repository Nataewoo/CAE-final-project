function p = fullcar_parameters()
% Edit here, then run fullcar_parameters with the model open to apply.
p = wheel_baseline();
p.mass = 4*p.m_q;                % kg, equivalent quarter masses
p.wheelbase = 2.90;              % m, assumed
p.cg_to_front = 1.45;            % m, assumed
p.cg_height = 0.55;              % m above ground, assumed
p.load_transfer_tau = 0.03;      % s, load transfer filter
p.v0 = 50/3.6;
p.lift_time = 1.0;
p.pedal_time = 3.0;
p.lift_decel = 0.80;             % m/s^2, rear regen request
p.pedal_decel = 2.20;            % m/s^2, additional pedal request
p.road_mu = 0.90;
p.charge_W = 20000;              % W, whole pack
p.soc_min = 0.05;
p.soc_taper = 0.02;
p.battery_energy_J = p.battery_voltage*p.battery_Ah*3600;
p.generator_Ke_wheel = 1.8;      % V/(rad/s), assumed wheel-referred
p.hold_Nm = 80;                  % each wheel, stopped with pedal held
p.scope_dt = p.log_dt;
p.tire_slip_grid = linspace(-1,1,1001);
s = abs(p.tire_slip_grid);
p.tire_mu = sign(p.tire_slip_grid).*(p.mu_c1*(1-exp(-p.mu_c2*s))-p.mu_c3*s)/p.mu_normalizer;
if nargout == 0
    assignin('base','fc',p);
    modelFile = fullfile(fileparts(mfilename('fullpath')),'CAE_FullCarBrake.slx');
    if isfile(modelFile)
        load_system(modelFile);
        ws = get_param('CAE_FullCarBrake','ModelWorkspace');
        assignin(ws,'fc',p);
    end
end
end

function p = wheel_baseline()
% First research model. SI units. Hardware values are illustrative assumptions.
% Park et al. 2016, DOI 10.7467/KSAE.2016.24.3.365, equations 8,9,13.
% Zhang et al. 2020, DOI 10.1177/1687814020925222, equations 1-4.
% Li et al. 2022, DOI 10.1049/itr2.12177, equation 11.
p.plant_dt = 1e-4;
p.control_dt = 1e-3;
p.log_dt = 1e-3;
p.stop_time = 16;
p.scenario = 1;
p.comfort_enabled = 1;
p.blend_enabled = 1;
p.abs_mode = 2;                 % 0 bypass, 1 rule based, 2 continuous PI
p.m_q = 450;
p.J_w = 1.4;
p.r_w = 0.32;
p.g = 9.81;
p.v0 = 50/3.6;
p.v_epsilon = 0.5;
p.v_abs_off = 1.5;
p.v_stop = 0.05;
p.d_stop = 0.5;
p.jerk_limit = 4;
p.reference_tau = 0.08;
p.lambda_target = 0.12;
p.abs_kp = 2200;
p.abs_ki = 6500;
p.rule_apply_rate = 3500;
p.rule_release_rate = 16000;
p.mu_c1 = 1.2801;
p.mu_c2 = 23.99;
p.mu_c3 = 0.52;
p.mu_lambda_peak = log(p.mu_c1*p.mu_c2/p.mu_c3)/p.mu_c2;
p.mu_normalizer = p.mu_c1*(1-exp(-p.mu_c2*p.mu_lambda_peak))-p.mu_c3*p.mu_lambda_peak;
p.regen_tau = 0.025;
p.regen_max = 650;              % Wheel-side torque allocated to this corner
p.regen_eta = 0.90;
p.fade_start = 1.5;             % Wheel peripheral speed in m/s
p.fade_end = 5;
p.preview_time = 0.12;          % Causal low-speed extrapolation only
p.battery_voltage = 350;
p.battery_Ah = 60;
p.soc0 = 0.50;
p.soc_max = 0.95;
p.emb_Kt = 0.10;
p.emb_J = 4e-5;
p.emb_N = 20;
p.emb_lead = 0.002;
p.emb_alpha = p.emb_lead/(2*pi*p.emb_N);
p.emb_gap = 0.00025;
p.emb_ready_gap = 0.00003;
p.emb_k1 = 18e6;
p.emb_k2 = 8e9;
p.emb_Fmax = 16000;
p.pad_mu = 0.38;
p.pad_radius = 0.125;
p.emb_torque_per_force = 2*p.pad_mu*p.pad_radius;
p.emb_Tmax = p.emb_torque_per_force*p.emb_Fmax;
p.emb_current_tau = 0.002;
p.emb_Imax = 12;
p.emb_speed_max = 300;
p.emb_friction = 0.025;
p.emb_viscous = 0.00015;
p.emb_friction_speed = 2;
p.emb_position_kp = 30;
p.emb_force_kp = 0.015;
p.emb_speed_kp = 0.04;
p.emb_speed_ki = 1.5;
p.emb_copper_R = 0.2;
p.emb_drive_eta = 0.85;
delta_max = 2*p.emb_Fmax/(p.emb_k1+sqrt(p.emb_k1^2+4*p.emb_k2*p.emb_Fmax));
p.contact_delta = linspace(0,delta_max,101);
p.contact_force = p.emb_k1*p.contact_delta+p.emb_k2*p.contact_delta.^2;
p.emb_theta_max = (p.emb_gap+delta_max)/p.emb_alpha;
end

