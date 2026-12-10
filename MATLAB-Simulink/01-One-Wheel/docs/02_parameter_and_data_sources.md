# 파라미터 및 데이터 출처

아래는 생성·실행 코드 기준이다. SLX 내부 값과의 대조 및 MATLAB 재실행은 하지 않았다.

## 모델 기본값 전체

~~~matlab
function p = brake_parameters()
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
~~~

## 주행 입력과 결과

- Lift, RegenLoss, LowMu, RoadTransition은 brake_test_inputs.m에서 생성한다. 초기 차속은 실행 스크립트에서 각각 50, 60, 80, 80 km/h로 설정한다.
- run_brake_project.m은 metrics.csv, lift_comfort_signals.csv, simulation_results.mat을 생성한다.
- verify_brake_project.m은 validation.csv, road_transition_signals.csv, validation_runs.mat을 생성한다.
- 로드셀 실험 데이터, CarMaker 로그, 실차 로그, 외부 주행 사이클을 읽는 경로는 실행 코드에서 확인되지 않았다.

## 수치 출처

- Park 2016은 EMB 식, Zhang 2020은 차량과 타이어 식, Li 2022는 회생 지연과 배분 구조의 참고다. 개별 하드웨어 수치는 가정이다.
- Burckhardt 계수의 직접 출처는 미기재다. 프로젝트의 회생 시정수 0.025 s와 문서에 인용한 Li의 0.01 s는 서로 다르다.

## 기본값 파일 밖의 숫자 포함 코드 줄

블록 배치 좌표와 인덱스도 포함한다.
~~~text
simulink/verify_brake_project.m:6:baseline=saved.logs{2};
simulink/verify_brake_project.m:7:p=brake_parameters(); p.plant_dt=p.plant_dt/2;
simulink/verify_brake_project.m:9:ib=find(baseline.time>0.5 & baseline.v<=0.1,1);
simulink/verify_brake_project.m:10:ih=find(half.time>0.5 & half.v<=0.1,1);
simulink/verify_brake_project.m:12:distanceChange=100*abs(half.distance(ih)-baseline.distance(ib))/baseline.distance(ib);
simulink/verify_brake_project.m:13:energyChange=100*abs(half.Enet_J(ih)-baseline.Enet_J(ib))/baseline.Enet_J(ib);
simulink/verify_brake_project.m:14:window=21;
simulink/verify_brake_project.m:16:valid=half.time>=0.5 & half.time<=half.time(ih) & half.v>0.2;
simulink/verify_brake_project.m:17:jb=max(abs(baseline.jerk(baseline.time>=0.5 & baseline.time<=baseline.time(ib) & baseline.v>0.2)));
simulink/verify_brake_project.m:18:jerkChange=100*abs(max(abs(jerkHalf(valid)))-jb)/jb;
simulink/verify_brake_project.m:20:p=brake_parameters(); p.scenario=3; p.v0=80/3.6;
simulink/verify_brake_project.m:21:p.abs_mode=0; p.stop_time=4;
simulink/verify_brake_project.m:23:noABSLock=sum(noABS.lambda>=0.95 & noABS.v>p.v_abs_off)*p.log_dt;
simulink/verify_brake_project.m:25:p=brake_parameters(); p.scenario=4; p.v0=80/3.6;
simulink/verify_brake_project.m:27:it=find(transition.time>0.5 & transition.v<=0.1,1);
simulink/verify_brake_project.m:29:transitionLock=sum(transition.lambda>=0.95 & transition.v>p.v_abs_off)*p.log_dt;
simulink/verify_brake_project.m:34:    [distanceChange<1;energyChange<1;jerkChange<2;noABSLock>0.1;transitionLock<0.1], ...
simulink/verify_brake_project.m:43:for k=1:numel(names), assignin(ws,names{k},p.(names{k})); end
simulink/verify_brake_project.m:46:print(['-s' mdl],'-dpng','-r100',fullfile(folder,'model_overview.png'));
simulink/verify_brake_project.m:47:print(['-s' mdl '/EMBPlant'],'-dpng','-r120',fullfile(folder,'emb_plant.png'));
simulink/verify_brake_project.m:52:for k=1:numel(names), assignin(ws,names{k},p.(names{k})); end
simulink/verify_brake_project.m:53:fprintf('Verification scenario %d, ABS %d, step %.6f s\n',p.scenario,p.abs_mode,p.plant_dt);
simulink/verify_brake_project.m:55:signals=array2table(squeeze(s.Data),'VariableNames',brake_log_names());
simulink/verify_brake_project.m:56:signals=addvars(signals,s.Time,'Before',1,'NewVariableNames','time');
simulink/run_brake_project.m:11:cases(1)=struct('name','Lift_basic','scenario',1,'smooth',0,'blend',0,'abs',1);
simulink/run_brake_project.m:12:cases(2)=struct('name','Lift_comfort','scenario',1,'smooth',1,'blend',1,'abs',2);
simulink/run_brake_project.m:14:for scenario=2:3
simulink/run_brake_project.m:15:    for variant=1:4
simulink/run_brake_project.m:16:        prefix='RegenLoss'; if scenario==3, prefix='LowMu'; end
simulink/run_brake_project.m:17:        cases(end+1)=struct('name',[prefix '_' variants{variant}], ...
simulink/run_brake_project.m:18:            'scenario',scenario,'smooth',1,'blend',mod(variant,2)==0, ...
simulink/run_brake_project.m:19:            'abs',1+(variant>=3));
simulink/run_brake_project.m:22:logs=cell(numel(cases),1); rows=cell(numel(cases),1);
simulink/run_brake_project.m:23:for k=1:numel(cases)
simulink/run_brake_project.m:27:    if p.scenario==2, p.v0=60/3.6; end
simulink/run_brake_project.m:28:    if p.scenario>=3, p.v0=80/3.6; end
simulink/run_brake_project.m:33:    signals=array2table(squeeze(series.Data),'VariableNames',brake_log_names());
simulink/run_brake_project.m:34:    signals=addvars(signals,series.Time,'Before',1,'NewVariableNames','time');
simulink/run_brake_project.m:36:    assert(min(signals.v)>-1e-8 && min(signals.omega_w)>-1e-8,'Negative speed.');
simulink/run_brake_project.m:37:    assert(max(signals.Fc)<=p.emb_Fmax+1,'Clamp force exceeds its physical limit.');
simulink/run_brake_project.m:38:    assert(max(signals.Tregen-signals.Tregen_max)<1,'Regeneration exceeds its instantaneous cap.');
simulink/run_brake_project.m:42:    fprintf('  stop %.3f s, %.2f m; jerk %.2f m/s^3; net %.3f Wh\n', ...
simulink/run_brake_project.m:43:        row.StopTime_s,row.StopDistance_m,row.PeakJerk_mps3,row.NetEnergy_Wh);
simulink/run_brake_project.m:45:summary=struct2table(vertcat(rows{:}));
simulink/run_brake_project.m:46:summary.EnergyRatio=nan(height(summary),1);
simulink/run_brake_project.m:47:summary.EnergyRatio(1:2)=summary.NetEnergy_Wh(1:2)/summary.NetEnergy_Wh(1);
simulink/run_brake_project.m:48:summary.EnergyRatio(3:6)=summary.NetEnergy_Wh(3:6)/summary.NetEnergy_Wh(3);
simulink/run_brake_project.m:49:summary.EnergyRatio(7:10)=summary.NetEnergy_Wh(7:10)/summary.NetEnergy_Wh(7);
simulink/run_brake_project.m:51:writetable(logs{2},fullfile(outdir,'lift_comfort_signals.csv'));
simulink/run_brake_project.m:61:for k=1:numel(names), assignin(ws,names{k},p.(names{k})); end
simulink/run_brake_project.m:66:window=max(3,2*floor(0.020/dt/2)+1);
simulink/run_brake_project.m:68:first=find(s.time>=0.5,1);
simulink/run_brake_project.m:69:stop=find(s.time>0.5 & s.v<=0.1,1);
simulink/run_brake_project.m:71:valid=s.time>=0.5 & s.time<=s.time(stop) & s.v>0.2;
simulink/run_brake_project.m:72:slipvalid=valid & s.v>p.v_abs_off & s.d_raw>=4;
simulink/run_brake_project.m:76:row.StopTime_s=s.time(stop)-0.5;
simulink/run_brake_project.m:78:row.PeakJerk_mps3=max(abs(s.jerk(valid)));
simulink/run_brake_project.m:79:row.RMSJerk_mps3=sqrt(mean(s.jerk(valid).^2));
simulink/run_brake_project.m:80:row.DecelRMSE_mps2=sqrt(mean((-s.accel(valid)-s.d_ref(valid)).^2));
simulink/run_brake_project.m:81:row.TorqueRMSE_Nm=sqrt(mean(Terror(valid).^2));
simulink/run_brake_project.m:82:row.TorqueDeficit_Nms=trapz(s.time(idx),max(-Terror(idx),0));
simulink/run_brake_project.m:83:row.TorqueExcess_Nms=trapz(s.time(idx),max(Terror(idx),0));
simulink/run_brake_project.m:85:if any(slipvalid), row.SlipRMSE=sqrt(mean((s.lambda(slipvalid)-p.lambda_target).^2)); end
simulink/run_brake_project.m:86:row.WheelLock_s=sum(s.lambda(idx)>=0.95 & s.v(idx)>p.v_abs_off)*dt;
simulink/run_brake_project.m:87:row.GrossEnergy_Wh=(s.Eregen_J(stop)-s.Eregen_J(first))/3600;
simulink/run_brake_project.m:88:row.NetEnergy_Wh=(s.Enet_J(stop)-s.Enet_J(first))/3600;
simulink/run_brake_project.m:89:row.EMBElectrical_Wh=trapz(s.time(idx),s.Pemb(idx))/3600;
simulink/run_brake_project.m:90:initial=0.5*p.m_q*s.v(first)^2+0.5*p.J_w*s.omega_w(first)^2;
simulink/run_brake_project.m:91:final=0.5*p.m_q*s.v(stop)^2+0.5*p.J_w*s.omega_w(stop)^2;
simulink/run_brake_project.m:94:row.EnergyBalanceError_pct=100*abs(initial-final-brakeWork-slipWork)/max(initial,1);
simulink/run_brake_project.m:95:assert(row.EnergyBalanceError_pct<2,'Mechanical energy balance error exceeds 2%%.');
simulink/build_brake_model.m:8:    close_system(mdl,0);
simulink/build_brake_model.m:14:for k=1:numel(names)
simulink/build_brake_model.m:17:set_param(mdl,'Solver','ode4','SolverType','Fixed-step', ...
simulink/build_brake_model.m:23:    'Park 2016: motor torque balance/contact. Zhang 2020: quarter-car/slip.\n' ...
simulink/build_brake_model.m:24:    'Li 2022: regenerative torque lag. Hardware parameters are assumptions.']));
simulink/build_brake_model.m:30:    'brake_reference',{'old_d','d_ref','0'},true);
simulink/build_brake_model.m:33:    'brake_abs',{'old_B','B','0';'old_error','error','0';'latch','abs_active','0'},true);
simulink/build_brake_model.m:37:    '[blend_enabled emb_Tmax preview_time fade_start fade_end v_stop 80]', ...
simulink/build_brake_model.m:38:    'brake_coordinator',{'old_R','Tregen_cmd','0';'old_E','Temb_cmd','0'},true);
simulink/build_brake_model.m:42:    'emb_k1 emb_k2 emb_Fmax emb_position_kp emb_force_kp emb_speed_kp ' ...
simulink/build_brake_model.m:44:    'brake_emb_controller',{'old_integral','speed_integral','0'},true);
simulink/build_brake_model.m:49:    '[r_w v_epsilon mu_c1 mu_c2 mu_c3 mu_normalizer m_q g v_stop]', ...
simulink/build_brake_model.m:54:    'TestInputs',[80 70 230 200];
simulink/build_brake_model.m:55:    'DecelReference',[420 70 600 220];
simulink/build_brake_model.m:56:    'SlipABS',[800 70 980 250];
simulink/build_brake_model.m:57:    'BrakeCoordinator',[1180 70 1400 355];
simulink/build_brake_model.m:58:    'RegenDrive',[1600 70 1800 250];
simulink/build_brake_model.m:59:    'EMBController',[1180 540 1400 770];
simulink/build_brake_model.m:60:    'EMBPlant',[1600 540 1800 800];
simulink/build_brake_model.m:61:    'QuarterVehicleWheel',[2020 70 2240 290];
simulink/build_brake_model.m:62:    'TireRoad',[2020 540 2240 720];
simulink/build_brake_model.m:63:    'Metrics',[420 510 690 980]};
simulink/build_brake_model.m:64:for k=1:size(positions,1)
simulink/build_brake_model.m:65:    set_param([mdl '/' positions{k,1}],'Position',positions{k,2}, ...
simulink/build_brake_model.m:66:        'BackgroundColor','lightBlue','ShowPortLabels','FromPortIcon','FontSize','12');
simulink/build_brake_model.m:67:    set_param([mdl '/' positions{k,1}],'ContentPreviewEnabled','off');
simulink/build_brake_model.m:69:set_param([mdl '/EMBPlant'],'BackgroundColor','[1 0.88 0.70]');
simulink/build_brake_model.m:70:set_param([mdl '/QuarterVehicleWheel'],'BackgroundColor','[1 0.88 0.70]');
simulink/build_brake_model.m:71:set_param([mdl '/TireRoad'],'BackgroundColor','[1 0.88 0.70]');
simulink/build_brake_model.m:72:set_param([mdl '/Metrics'],'BackgroundColor','[0.85 1 0.85]');
simulink/build_brake_model.m:74:    'SampleTime','control_dt','Position',[15 100 45 125]);
simulink/build_brake_model.m:75:add_line(mdl,'Clock/1','TestInputs/1','autorouting','on');
simulink/build_brake_model.m:104:note.Position=[70 1090];
simulink/build_brake_model.m:108:print(['-s' mdl],'-dpng','-r100',fullfile(folder,'model_overview.png'));
simulink/build_brake_model.m:115:n=numel(inputs); ns=size(states,1);
simulink/build_brake_model.m:116:add_block('simulink/Signal Routing/Mux',[s '/Inputs'],'Inputs',num2str(n+ns));
simulink/build_brake_model.m:123:for k=1:n
simulink/build_brake_model.m:124:    add_block('simulink/Ports & Subsystems/In1',[s '/' inputs{k}],'Port',num2str(k));
simulink/build_brake_model.m:129:            'SampleTime','control_dt','InitialCondition','0');
simulink/build_brake_model.m:131:        add_line(s,[src '/1'],[sample '/1']);
simulink/build_brake_model.m:134:    add_line(s,[src '/1'],['Inputs/' num2str(k)]);
simulink/build_brake_model.m:136:for k=1:ns
simulink/build_brake_model.m:137:    state=states{k,1};
simulink/build_brake_model.m:139:        'SampleTime','control_dt','InitialCondition',states{k,3});
simulink/build_brake_model.m:140:    add_line(s,[state '/1'],['Inputs/' num2str(n+k)]);
simulink/build_brake_model.m:142:add_line(s,'Inputs/1','Equation/1');
simulink/build_brake_model.m:143:add_line(s,'Parameters/1','Equation/2');
simulink/build_brake_model.m:144:add_block('simulink/Signal Routing/Demux',[s '/Outputs'],'Outputs',num2str(numel(outputs)));
simulink/build_brake_model.m:145:add_line(s,'Equation/1','Outputs/1');
simulink/build_brake_model.m:146:for k=1:numel(outputs)
simulink/build_brake_model.m:147:    add_block('simulink/Ports & Subsystems/Out1',[s '/' outputs{k}],'Port',num2str(k));
simulink/build_brake_model.m:148:    add_line(s,['Outputs/' num2str(k)],[outputs{k} '/1']);
simulink/build_brake_model.m:150:for k=1:ns
simulink/build_brake_model.m:151:    index=find(strcmp(outputs,states{k,2}),1);
simulink/build_brake_model.m:152:    add_line(s,['Outputs/' num2str(index)],[states{k,1} '/1']);
simulink/build_brake_model.m:160:for k=1:4
simulink/build_brake_model.m:161:    add_block('simulink/Ports & Subsystems/In1',[s '/' in{k}],'Port',num2str(k));
simulink/build_brake_model.m:168:    'SampleTime','control_dt','InitialCondition','0');
simulink/build_brake_model.m:174:for k=1:3
simulink/build_brake_model.m:175:    add_block('simulink/Ports & Subsystems/Out1',[s '/' out{k}],'Port',num2str(k));
simulink/build_brake_model.m:177:add_line(s,'omega_w/1','AvailableTorque/1'); add_line(s,'Pcharge/1','AvailableTorque/2');
simulink/build_brake_model.m:178:add_line(s,'SOC/1','AvailableTorque/3'); add_line(s,'AvailableTorque/1','Tregen_max/1');
simulink/build_brake_model.m:179:add_line(s,'AvailableTorque/1','LimitSample/1'); add_line(s,'command/1','CommandSample/1');
simulink/build_brake_model.m:180:add_line(s,'CommandSample/1','TorqueResponse/1'); add_line(s,'LimitSample/1','TorqueResponse/2');
simulink/build_brake_model.m:181:add_line(s,'TorqueState/1','TorqueResponse/3'); add_line(s,'TorqueResponse/2','TorqueState/1');
simulink/build_brake_model.m:182:add_line(s,'TorqueResponse/1','Tregen/1'); add_line(s,'TorqueResponse/1','WheelPower/1');
simulink/build_brake_model.m:183:add_line(s,'omega_w/1','WheelPower/2'); add_line(s,'WheelPower/1','Efficiency/1');
simulink/build_brake_model.m:184:add_line(s,'Efficiency/1','Pregen/1'); Simulink.BlockDiagram.arrangeSystem(s);
simulink/build_brake_model.m:189:add_block('simulink/Ports & Subsystems/In1',[s '/iq_cmd']);
simulink/build_brake_model.m:191:add_block('simulink/Math Operations/Gain',[s '/CurrentBandwidth'],'Gain','1/emb_current_tau');
simulink/build_brake_model.m:196:add_block('simulink/Math Operations/Gain',[s '/InverseInertia'],'Gain','1/emb_J');
simulink/build_brake_model.m:199:    'LowerSaturationLimit','0','UpperSaturationLimit','emb_theta_max');
simulink/build_brake_model.m:206:    'LowerLimit','0','UpperLimit','contact_delta(end)');
simulink/build_brake_model.m:207:add_block('simulink/Lookup Tables/1-D Lookup Table',[s '/ContactForceTable'], ...
simulink/build_brake_model.m:208:    'BreakpointsForDimension1','contact_delta','Table','contact_force', ...
simulink/build_brake_model.m:213:for k=1:5
simulink/build_brake_model.m:214:    add_block('simulink/Ports & Subsystems/Out1',[s '/' out{k}],'Port',num2str(k));
simulink/build_brake_model.m:216:links={'iq_cmd/1','CurrentError/1';'MotorCurrent/1','CurrentError/2'; ...
simulink/build_brake_model.m:217:    'CurrentError/1','CurrentBandwidth/1';'CurrentBandwidth/1','MotorCurrent/1'; ...
simulink/build_brake_model.m:218:    'MotorCurrent/1','MotorTorque/1';'MotorTorque/1','TorqueBalance/1'; ...
simulink/build_brake_model.m:219:    'TorqueBalance/1','InverseInertia/1';'InverseInertia/1','MotorSpeed/1'; ...
simulink/build_brake_model.m:220:    'MotorSpeed/1','MotorAngle/1';'MotorSpeed/1','ViscousFriction/1'; ...
simulink/build_brake_model.m:221:    'MotorSpeed/1','SmoothCoulombFriction/1';'ViscousFriction/1','TorqueBalance/3'; ...
simulink/build_brake_model.m:222:    'SmoothCoulombFriction/1','TorqueBalance/4';'MotorAngle/1','ScrewDisplacement/1'; ...
simulink/build_brake_model.m:223:    'ScrewDisplacement/1','SubtractClearance/1';'SubtractClearance/1','ContactCompression/1'; ...
simulink/build_brake_model.m:224:    'ContactCompression/1','ContactForceTable/1';'ContactForceTable/1','ReflectedLoadTorque/1'; ...
simulink/build_brake_model.m:225:    'ReflectedLoadTorque/1','TorqueBalance/2';'ContactForceTable/1','TwoPadBrakeTorque/1'; ...
simulink/build_brake_model.m:226:    'TwoPadBrakeTorque/1','Temb/1';'ContactForceTable/1','Fc/1'; ...
simulink/build_brake_model.m:227:    'MotorAngle/1','theta_e/1';'MotorSpeed/1','omega_e/1';'MotorCurrent/1','iq/1'};
simulink/build_brake_model.m:229:    'iq_cmd',[30 140 60 160];'CurrentError',[110 130 140 170];
simulink/build_brake_model.m:230:    'CurrentBandwidth',[180 120 250 180];'MotorCurrent',[290 120 330 180];
simulink/build_brake_model.m:231:    'MotorTorque',[380 120 450 180];'TorqueBalance',[510 130 540 170];
simulink/build_brake_model.m:232:    'InverseInertia',[590 120 660 180];'MotorSpeed',[710 120 750 180];
simulink/build_brake_model.m:233:    'MotorAngle',[810 120 850 180];'ScrewDisplacement',[900 120 990 180];
simulink/build_brake_model.m:234:    'SubtractClearance',[1030 125 1090 175];'ContactCompression',[1130 125 1190 175];
simulink/build_brake_model.m:235:    'ContactForceTable',[1230 115 1340 185];'TwoPadBrakeTorque',[1410 120 1500 180];
simulink/build_brake_model.m:236:    'ReflectedLoadTorque',[1230 350 1340 400];'ViscousFriction',[710 410 800 460];
simulink/build_brake_model.m:237:    'SmoothCoulombFriction',[590 500 730 550];
simulink/build_brake_model.m:238:    'Temb',[1550 140 1580 160];'Fc',[1370 270 1400 290];
simulink/build_brake_model.m:239:    'theta_e',[810 270 840 290];'omega_e',[710 320 740 340];'iq',[290 270 320 290]};
simulink/build_brake_model.m:240:for k=1:size(layout,1), set_param([s '/' layout{k,1}],'Position',layout{k,2}); end
simulink/build_brake_model.m:241:for k=1:size(links,1), add_line(s,links{k,1},links{k,2},'autorouting','on'); end
simulink/build_brake_model.m:242:a=Simulink.Annotation(s,sprintf(['Park 2016, Eqs. 8,9,13.\n' ...
simulink/build_brake_model.m:244:    'delta = max(alpha*theta-gap,0); Temb = 2*mu_pad*r_eff*Fc\n' ...
simulink/build_brake_model.m:246:a.Position=[20 20];
simulink/build_brake_model.m:252:for k=1:4, add_block('simulink/Ports & Subsystems/In1',[s '/' in{k}],'Port',num2str(k)); end
simulink/build_brake_model.m:255:add_block('simulink/Continuous/Integrator',[s '/VehicleSpeed'],'InitialCondition','v0', ...
simulink/build_brake_model.m:256:    'LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf');
simulink/build_brake_model.m:257:add_block('simulink/Continuous/Integrator',[s '/WheelSpeed'],'InitialCondition','v0/r_w', ...
simulink/build_brake_model.m:258:    'LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf');
simulink/build_brake_model.m:261:for k=1:4, add_block('simulink/Ports & Subsystems/Out1',[s '/' out{k}],'Port',num2str(k)); end
simulink/build_brake_model.m:262:links={'Fx/1','NewtonEquations/1';'Tregen/1','NewtonEquations/2';'Temb/1','NewtonEquations/3'; ...
simulink/build_brake_model.m:263:    'VehicleSpeed/1','NewtonEquations/4';'WheelSpeed/1','NewtonEquations/5'; ...
simulink/build_brake_model.m:264:    'd_raw/1','NewtonEquations/6';'NewtonEquations/1','VehicleSpeed/1'; ...
simulink/build_brake_model.m:265:    'NewtonEquations/2','WheelSpeed/1';'VehicleSpeed/1','Distance/1'; ...
simulink/build_brake_model.m:266:    'VehicleSpeed/1','v/1';'WheelSpeed/1','omega_w/1';'Distance/1','distance/1';'NewtonEquations/1','accel/1'};
simulink/build_brake_model.m:267:for k=1:size(links,1), add_line(s,links{k,1},links{k,2}); end
simulink/build_brake_model.m:275:for k=1:numel(in), add_block('simulink/Ports & Subsystems/In1',[s '/' in{k}],'Port',num2str(k)); end
simulink/build_brake_model.m:276:add_block('simulink/Signal Routing/Mux',[s '/MotorSignals'],'Inputs','2');
simulink/build_brake_model.m:278:    'Expr','0.5*(emb_Kt*u(1)*u(2)+abs(emb_Kt*u(1)*u(2)))/emb_drive_eta+emb_copper_R*u(1)^2');
simulink/build_brake_model.m:283:    'Gain','1/(battery_voltage*battery_Ah*3600)');
simulink/build_brake_model.m:284:add_block('simulink/Math Operations/Bias',[s '/InitialSOC'],'Bias','soc0');
simulink/build_brake_model.m:285:add_block('simulink/Ports & Subsystems/Out1',[s '/SOC']);
simulink/build_brake_model.m:286:add_line(s,'iq/1','MotorSignals/1'); add_line(s,'omega_e/1','MotorSignals/2');
simulink/build_brake_model.m:287:add_line(s,'MotorSignals/1','EMBElectricalPower/1');
simulink/build_brake_model.m:288:add_line(s,'Pregen/1','NetBatteryPower/1'); add_line(s,'EMBElectricalPower/1','NetBatteryPower/2');
simulink/build_brake_model.m:289:add_line(s,'NetBatteryPower/1','NetEnergyJ/1'); add_line(s,'Pregen/1','RegenEnergyJ/1');
simulink/build_brake_model.m:290:add_line(s,'NetEnergyJ/1','EnergyToSOC/1'); add_line(s,'EnergyToSOC/1','InitialSOC/1');
simulink/build_brake_model.m:291:add_line(s,'InitialSOC/1','SOC/1');
simulink/build_brake_model.m:292:add_block('simulink/Signal Routing/Mux',[s '/LogSignals'],'Inputs','26');
simulink/build_brake_model.m:293:for k=1:numel(in), add_line(s,[in{k} '/1'],['LogSignals/' num2str(k)]); end
simulink/build_brake_model.m:295:for k=1:5, add_line(s,[extra{k} '/1'],['LogSignals/' num2str(21+k)]); end
simulink/build_brake_model.m:298:add_line(s,'LogSignals/1','BrakeLog/1');
simulink/build_brake_model.m:299:add_block('simulink/Sinks/Scope',[s '/InspectSignals'],'NumInputPorts','1');
simulink/build_brake_model.m:300:add_line(s,'LogSignals/1','InspectSignals/1');
simulink/build_brake_model.m:306:for k=1:n
simulink/build_brake_model.m:307:    y=pos(2)+(pos(4)-pos(2))*k/(n+1);
simulink/build_brake_model.m:311:        'Position',[pos(3)+10 y-8 pos(3)+90 y+8]);
simulink/build_brake_model.m:312:    add_line(mdl,[block '/' num2str(k)],['send_' tags{k} '/1']);
simulink/build_brake_model.m:318:for k=1:n
simulink/build_brake_model.m:319:    y=pos(2)+(pos(4)-pos(2))*k/(n+1);
simulink/build_brake_model.m:323:        'Position',[pos(1)-100 y-8 pos(1)-10 y+8]);
simulink/build_brake_model.m:324:    add_line(mdl,[name '/1'],[block '/' num2str(k)]);
simulink/equations\brake_abs.m:4:lambda=u(1); v=u(2); demand=u(3); oldB=u(4); olde=u(5); active=u(6);
simulink/equations\brake_abs.m:5:Ts=p(1); mode=p(2); target=p(3); Kp=p(4); Ki=p(5); vlow=p(6);
simulink/equations\brake_abs.m:7:if mode==0 || v<=vlow || demand<=0
simulink/equations\brake_abs.m:8:    B=demand; active=0;
simulink/equations\brake_abs.m:9:elseif active<0.5 && lambda<target
simulink/equations\brake_abs.m:12:    if active<0.5
simulink/equations\brake_abs.m:15:    active=1;
simulink/equations\brake_abs.m:16:    if mode==1
simulink/equations\brake_abs.m:17:        rate=0;
simulink/equations\brake_abs.m:18:        if lambda<target-0.02
simulink/equations\brake_abs.m:19:            rate=p(7);
simulink/equations\brake_abs.m:20:        elseif lambda>target+0.02
simulink/equations\brake_abs.m:21:            rate=-p(8);
simulink/equations\brake_abs.m:27:    B=min(max(B,0),demand);
simulink/equations\brake_abs.m:29:release=double(active>0.5 && B<oldB-0.1);
simulink/equations\brake_coordinator.m:4:B=u(1); Tmax=u(2); TR=u(3); TE=u(4); v=u(5); d=u(6);
simulink/equations\brake_coordinator.m:5:active=u(7); release=u(8); raw=u(9); oldR=u(10); oldE=u(11);
simulink/equations\brake_coordinator.m:6:improved=p(1); Emax=p(2); tpreview=p(3); vlo=p(4); vhi=p(5);
simulink/equations\brake_coordinator.m:8:E=max(0,B-Rnom); R=Rnom;
simulink/equations\brake_coordinator.m:9:if improved>0 && active<0.5
simulink/equations\brake_coordinator.m:10:    qnow=min(max((v-vlo)/(vhi-vlo),0),1);
simulink/equations\brake_coordinator.m:11:    qnext=min(max((v-tpreview*d-vlo)/(vhi-vlo),0),1);
simulink/equations\brake_coordinator.m:13:    if qnow>1e-6
simulink/equations\brake_coordinator.m:16:    E=min(max(B-min(B,predicted),0),Emax);
simulink/equations\brake_coordinator.m:17:    R=min(Tmax,max(B-TE,0));
simulink/equations\brake_coordinator.m:20:if active>0.5 && (release>0.5 || TR+TE>B+5)
simulink/equations\brake_coordinator.m:21:    R=min([R,oldR,max(B-TE,0)]);
simulink/equations\brake_coordinator.m:22:    E=min([E,oldE,max(B-TR,0)]);
simulink/equations\brake_coordinator.m:24:E=min(max(E,0),Emax);
simulink/equations\brake_coordinator.m:25:R=min(max(R,0),Tmax);
simulink/equations\brake_coordinator.m:26:ready=double(raw>0 && (improved>0 || active>0.5));
simulink/equations\brake_coordinator.m:27:if v<=p(6) && raw>0
simulink/equations\brake_coordinator.m:28:    R=0; E=p(7); ready=1;    % Clamp force maintained at standstill
simulink/equations\brake_emb_controller.m:3:T=max(u(1),0); F=u(2); theta=u(3); omega=u(4); ready=u(5); z=u(6);
simulink/equations\brake_emb_controller.m:4:Ts=p(1); factor=p(2); alpha=p(3); gap=p(4); readygap=p(5);
simulink/equations\brake_emb_controller.m:5:k1=p(6); k2=p(7); Fmax=p(8); Ktheta=p(9); KF=p(10);
simulink/equations\brake_emb_controller.m:6:Kw=p(11); Kiw=p(12); Kt=p(13); Imax=p(14); wmax=p(15);
simulink/equations\brake_emb_controller.m:8:if Fref>0
simulink/equations\brake_emb_controller.m:9:    delta=2*Fref/(k1+sqrt(k1*k1+4*k2*Fref));
simulink/equations\brake_emb_controller.m:11:elseif ready>0.5
simulink/equations\brake_emb_controller.m:14:    thetaRef=0;
simulink/equations\brake_emb_controller.m:19:ff=(alpha*F+p(16)*omega+p(17)*tanh(wref/p(18)))/Kt;
simulink/equations\brake_emb_controller.m:22:znext=z+Ts*(ew+(iq-unsat)/max(Kw,1e-6));
simulink/equations\brake_reference.m:2:% State u(3) is explicit Unit Delay feedback, not a hidden persistent state.
simulink/equations\brake_reference.m:3:raw=u(1); v=u(2); old=u(3);
simulink/equations\brake_reference.m:4:Ts=p(1); smooth=p(2); tau=p(3); jmax=p(4);
simulink/equations\brake_reference.m:5:vlow=p(5); dstop=p(6); mass=p(7); radius=p(8); inertia=p(9);
simulink/equations\brake_reference.m:7:if v<vlow && raw>0
simulink/equations\brake_reference.m:10:if smooth>0 && raw<4
simulink/equations\brake_reference.m:12:    d=max(0,old+Ts*rate);
simulink/equations\brake_reference.m:16:if v<=p(10)
simulink/equations\brake_reference.m:17:    d=0;
simulink/equations\brake_regen_limits.m:3:w=max(u(1),0); power=max(u(2),0); soc=u(3);
simulink/equations\brake_regen_limits.m:4:q=min(max((p(1)*w-p(2))/(p(3)-p(2)),0),1);
simulink/equations\brake_regen_limits.m:5:cap=q*min(p(4),power/(p(5)*max(w,0.1)));
simulink/equations\brake_regen_limits.m:6:if soc>=p(6)
simulink/equations\brake_regen_limits.m:7:    cap=0;
simulink/equations\brake_regen_step.m:2:command=u(1); cap=u(2); state=u(3);
simulink/equations\brake_regen_step.m:3:command=min(max(command,0),cap);
simulink/equations\brake_regen_step.m:4:next=min(max(state+(1-exp(-p(1)/p(2)))*(command-state),0),cap);
simulink/equations\brake_regen_step.m:5:actual=min(max(state,0),cap);
simulink/equations\brake_test_inputs.m:3:t=u(1); scenario=p(1);
simulink/equations\brake_test_inputs.m:4:d=0; mu=0.9; power=20000;
simulink/equations\brake_test_inputs.m:5:if t>=0.5
simulink/equations\brake_test_inputs.m:6:    if scenario==1
simulink/equations\brake_test_inputs.m:7:        d=1.8;                  % Accelerator release, then stop
simulink/equations\brake_test_inputs.m:8:    elseif scenario==2
simulink/equations\brake_test_inputs.m:9:        d=2*min((t-0.5)/0.4,1);
simulink/equations\brake_test_inputs.m:10:        if t>=2
simulink/equations\brake_test_inputs.m:11:            power=2500;         % Unannounced hard charging-power reduction
simulink/equations\brake_test_inputs.m:13:    elseif scenario==3
simulink/equations\brake_test_inputs.m:14:        d=6*min((t-0.5)/0.15,1);
simulink/equations\brake_test_inputs.m:15:        mu=0.28;
simulink/equations\brake_test_inputs.m:17:        d=6*min((t-0.5)/0.15,1);
simulink/equations\brake_test_inputs.m:18:        if t>=2
simulink/equations\brake_test_inputs.m:19:            mu=0.28;            % Dry-to-low-mu transition
simulink/equations\brake_tire.m:2:v=max(u(1),0); w=max(u(2),0); mupeak=u(3);
simulink/equations\brake_tire.m:3:lambda=(v-p(1)*w)/max(v,p(2));
simulink/equations\brake_tire.m:4:s=min(abs(lambda),1);
simulink/equations\brake_tire.m:5:mu=max(0,p(3)*(1-exp(-p(4)*s))-p(5)*s)*mupeak/p(6);
simulink/equations\brake_tire.m:6:Fx=sign(lambda)*mu*p(7)*p(8);
simulink/equations\brake_tire.m:7:if v<=p(9) && p(1)*w<=0.15
simulink/equations\brake_tire.m:8:    Fx=0;
simulink/equations\brake_vehicle_accel.m:2:Fx=u(1); TR=u(2); TE=u(3); v=u(4); w=u(5); raw=u(6);
simulink/equations\brake_vehicle_accel.m:3:av=-Fx/p(1);
simulink/equations\brake_vehicle_accel.m:4:aw=(p(2)*Fx-TR-TE)/p(3);
simulink/equations\brake_vehicle_accel.m:5:if v<=p(4) && raw>0
simulink/equations\brake_vehicle_accel.m:6:    av=0;
simulink/equations\brake_vehicle_accel.m:7:    aw=min(aw,0);
simulink/equations\brake_vehicle_accel.m:9:if v<=0 && av<0
simulink/equations\brake_vehicle_accel.m:10:    av=0;
simulink/equations\brake_vehicle_accel.m:12:if w<=0 && aw<0
simulink/equations\brake_vehicle_accel.m:13:    aw=0;
~~~
