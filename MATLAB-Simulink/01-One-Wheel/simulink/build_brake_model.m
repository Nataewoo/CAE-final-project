function modelFile = build_brake_model()
% Generate an editable equation-based model using MATLAB and Simulink only.
folder=fileparts(mfilename('fullpath'));
addpath(folder);
mdl='CAE_SingleWheelBrake';
modelFile=fullfile(folder,[mdl '.slx']);
if bdIsLoaded(mdl)
    close_system(mdl,0);
end
new_system(mdl);
p=brake_parameters();
ws=get_param(mdl,'ModelWorkspace');
names=fieldnames(p);
for k=1:numel(names)
    assignin(ws,names{k},p.(names{k}));
end
set_param(mdl,'Solver','ode4','SolverType','Fixed-step', ...
    'FixedStep','plant_dt','StopTime','stop_time', ...
    'ReturnWorkspaceOutputs','on','SignalLogging','off', ...
    'SaveOutput','off','SaveTime','off','AlgebraicLoopMsg','error');
set_param(mdl,'Description',sprintf(['Single-wheel regenerative + EMB braking.\n' ...
    'Open subsystems to inspect equations. Positive wheel-side braking torque.\n' ...
    'Park 2016: motor torque balance/contact. Zhang 2020: quarter-car/slip.\n' ...
    'Li 2022: regenerative torque lag. Hardware parameters are assumptions.']));

algorithm(mdl,'TestInputs',{'time'},{'d_raw','mu_peak','Pcharge'}, ...
    '[scenario]','brake_test_inputs',{},false);
algorithm(mdl,'DecelReference',{'d_raw','v'},{'d_ref','Treq'}, ...
    '[control_dt comfort_enabled reference_tau jerk_limit v_abs_off d_stop m_q r_w J_w v_stop]', ...
    'brake_reference',{'old_d','d_ref','0'},true);
algorithm(mdl,'SlipABS',{'lambda','v','Treq'},{'B','abs_active','release','error'}, ...
    '[control_dt abs_mode lambda_target abs_kp abs_ki v_abs_off rule_apply_rate rule_release_rate]', ...
    'brake_abs',{'old_B','B','0';'old_error','error','0';'latch','abs_active','0'},true);
algorithm(mdl,'BrakeCoordinator', ...
    {'B','Tregen_max','Tregen','Temb','v','d_ref','abs_active','release','d_raw'}, ...
    {'Tregen_cmd','Temb_cmd','ready'}, ...
    '[blend_enabled emb_Tmax preview_time fade_start fade_end v_stop 80]', ...
    'brake_coordinator',{'old_R','Tregen_cmd','0';'old_E','Temb_cmd','0'},true);
algorithm(mdl,'EMBController',{'Temb_cmd','Fc','theta_e','omega_e','ready'}, ...
    {'iq_cmd','speed_integral','Fc_ref','theta_ref'}, ...
    ['[control_dt emb_torque_per_force emb_alpha emb_gap emb_ready_gap ' ...
    'emb_k1 emb_k2 emb_Fmax emb_position_kp emb_force_kp emb_speed_kp ' ...
    'emb_speed_ki emb_Kt emb_Imax emb_speed_max emb_viscous emb_friction emb_friction_speed]'], ...
    'brake_emb_controller',{'old_integral','speed_integral','0'},true);
buildRegen(mdl);
buildEmb(mdl);
buildVehicle(mdl);
algorithm(mdl,'TireRoad',{'v','omega_w','mu_peak'},{'Fx','lambda','mu'}, ...
    '[r_w v_epsilon mu_c1 mu_c2 mu_c3 mu_normalizer m_q g v_stop]', ...
    'brake_tire',{},false);
buildMetrics(mdl);

positions={
    'TestInputs',[80 70 230 200];
    'DecelReference',[420 70 600 220];
    'SlipABS',[800 70 980 250];
    'BrakeCoordinator',[1180 70 1400 355];
    'RegenDrive',[1600 70 1800 250];
    'EMBController',[1180 540 1400 770];
    'EMBPlant',[1600 540 1800 800];
    'QuarterVehicleWheel',[2020 70 2240 290];
    'TireRoad',[2020 540 2240 720];
    'Metrics',[420 510 690 980]};
for k=1:size(positions,1)
    set_param([mdl '/' positions{k,1}],'Position',positions{k,2}, ...
        'BackgroundColor','lightBlue','ShowPortLabels','FromPortIcon','FontSize','12');
    set_param([mdl '/' positions{k,1}],'ContentPreviewEnabled','off');
end
set_param([mdl '/EMBPlant'],'BackgroundColor','[1 0.88 0.70]');
set_param([mdl '/QuarterVehicleWheel'],'BackgroundColor','[1 0.88 0.70]');
set_param([mdl '/TireRoad'],'BackgroundColor','[1 0.88 0.70]');
set_param([mdl '/Metrics'],'BackgroundColor','[0.85 1 0.85]');
add_block('simulink/Sources/Digital Clock',[mdl '/Clock'], ...
    'SampleTime','control_dt','Position',[15 100 45 125]);
add_line(mdl,'Clock/1','TestInputs/1','autorouting','on');

% Explicit named signal routing avoids long crossing wires on the overview.
publish(mdl,'TestInputs',{'d_raw','mu_peak','Pcharge'});
publish(mdl,'DecelReference',{'d_ref','Treq'});
publish(mdl,'SlipABS',{'B','abs_active','release','abs_error'});
publish(mdl,'BrakeCoordinator',{'Tregen_cmd','Temb_cmd','ready'});
publish(mdl,'EMBController',{'iq_cmd','speed_integral','Fc_ref','theta_ref'});
publish(mdl,'RegenDrive',{'Tregen','Tregen_max','Pregen'});
publish(mdl,'EMBPlant',{'Temb','Fc','theta_e','omega_e','iq'});
publish(mdl,'QuarterVehicleWheel',{'v','omega_w','distance','accel'});
publish(mdl,'TireRoad',{'Fx','lambda','mu'});
publish(mdl,'Metrics',{'SOC'});
subscribe(mdl,'DecelReference',{'d_raw','v'});
subscribe(mdl,'SlipABS',{'lambda','v','Treq'});
subscribe(mdl,'BrakeCoordinator',{'B','Tregen_max','Tregen','Temb','v','d_ref','abs_active','release','d_raw'});
subscribe(mdl,'RegenDrive',{'Tregen_cmd','omega_w','Pcharge','SOC'});
subscribe(mdl,'EMBController',{'Temb_cmd','Fc','theta_e','omega_e','ready'});
subscribe(mdl,'EMBPlant',{'iq_cmd'});
subscribe(mdl,'QuarterVehicleWheel',{'Fx','Tregen','Temb','d_raw'});
subscribe(mdl,'TireRoad',{'v','omega_w','mu_peak'});
subscribe(mdl,'Metrics',{'v','omega_w','distance','accel','d_ref','Treq','B', ...
    'Tregen','Temb','lambda','Fc','iq','omega_e','theta_e','Tregen_max', ...
    'Pregen','mu_peak','abs_active','d_raw','Fc_ref','Fx'});

note=Simulink.Annotation(mdl,sprintf(['SINGLE-WHEEL REGENERATIVE / EMB BRAKING\n' ...
    'Blue = control   Orange = plant   Green = measurements\n' ...
    'Named routing tags carry feedback. Open each subsystem to inspect equations.\n' ...
    'run_brake_project runs accelerator-release, regen-loss and low-mu comparisons.']));
note.Position=[70 1090];
set_param(mdl,'SimulationCommand','update');
save_system(mdl,modelFile);
set_param(mdl,'ZoomFactor','FitSystem');
print(['-s' mdl],'-dpng','-r100',fullfile(folder,'model_overview.png'));
fprintf('Created %s\n',modelFile);
end

function algorithm(parent,name,inputs,outputs,parameters,source,states,sampled)
s=[parent '/' name];
add_block('built-in/Subsystem',s);
n=numel(inputs); ns=size(states,1);
add_block('simulink/Signal Routing/Mux',[s '/Inputs'],'Inputs',num2str(n+ns));
add_block('simulink/Sources/Constant',[s '/Parameters'],'Value',parameters);
add_block('simulink/User-Defined Functions/MATLAB Function',[s '/Equation']);
root=sfroot;
chart=root.find('-isa','Stateflow.EMChart','Path',[s '/Equation']);
folder=fileparts(mfilename('fullpath'));
chart.Script=fileread(fullfile(folder,'equations',[source '.m']));
for k=1:n
    add_block('simulink/Ports & Subsystems/In1',[s '/' inputs{k}],'Port',num2str(k));
    src=inputs{k};
    if sampled
        sample=['Sample_' inputs{k}];
        add_block('simulink/Discrete/Unit Delay',[s '/' sample], ...
            'SampleTime','control_dt','InitialCondition','0');
        % Each controller reads the previous tick, breaking actuator feedback loops.
        add_line(s,[src '/1'],[sample '/1']);
        src=sample;
    end
    add_line(s,[src '/1'],['Inputs/' num2str(k)]);
end
for k=1:ns
    state=states{k,1};
    add_block('simulink/Discrete/Unit Delay',[s '/' state], ...
        'SampleTime','control_dt','InitialCondition',states{k,3});
    add_line(s,[state '/1'],['Inputs/' num2str(n+k)]);
end
add_line(s,'Inputs/1','Equation/1');
add_line(s,'Parameters/1','Equation/2');
add_block('simulink/Signal Routing/Demux',[s '/Outputs'],'Outputs',num2str(numel(outputs)));
add_line(s,'Equation/1','Outputs/1');
for k=1:numel(outputs)
    add_block('simulink/Ports & Subsystems/Out1',[s '/' outputs{k}],'Port',num2str(k));
    add_line(s,['Outputs/' num2str(k)],[outputs{k} '/1']);
end
for k=1:ns
    index=find(strcmp(outputs,states{k,2}),1);
    add_line(s,['Outputs/' num2str(index)],[states{k,1} '/1']);
end
Simulink.BlockDiagram.arrangeSystem(s);
end

function buildRegen(mdl)
s=[mdl '/RegenDrive']; add_block('built-in/Subsystem',s);
in={'command','omega_w','Pcharge','SOC'};
for k=1:4
    add_block('simulink/Ports & Subsystems/In1',[s '/' in{k}],'Port',num2str(k));
end
algorithm(s,'AvailableTorque',{'omega_w','Pcharge','SOC'},{'limit'}, ...
    '[r_w fade_start fade_end regen_max regen_eta soc_max]','brake_regen_limits',{},false);
algorithm(s,'TorqueResponse',{'command','limit','state'},{'actual','next'}, ...
    '[control_dt regen_tau]','brake_regen_step',{},false);
add_block('simulink/Discrete/Unit Delay',[s '/TorqueState'], ...
    'SampleTime','control_dt','InitialCondition','0');
add_block('simulink/Discrete/Zero-Order Hold',[s '/CommandSample'],'SampleTime','control_dt');
add_block('simulink/Discrete/Zero-Order Hold',[s '/LimitSample'],'SampleTime','control_dt');
add_block('simulink/Math Operations/Product',[s '/WheelPower']);
add_block('simulink/Math Operations/Gain',[s '/Efficiency'],'Gain','regen_eta');
out={'Tregen','Tregen_max','Pregen'};
for k=1:3
    add_block('simulink/Ports & Subsystems/Out1',[s '/' out{k}],'Port',num2str(k));
end
add_line(s,'omega_w/1','AvailableTorque/1'); add_line(s,'Pcharge/1','AvailableTorque/2');
add_line(s,'SOC/1','AvailableTorque/3'); add_line(s,'AvailableTorque/1','Tregen_max/1');
add_line(s,'AvailableTorque/1','LimitSample/1'); add_line(s,'command/1','CommandSample/1');
add_line(s,'CommandSample/1','TorqueResponse/1'); add_line(s,'LimitSample/1','TorqueResponse/2');
add_line(s,'TorqueState/1','TorqueResponse/3'); add_line(s,'TorqueResponse/2','TorqueState/1');
add_line(s,'TorqueResponse/1','Tregen/1'); add_line(s,'TorqueResponse/1','WheelPower/1');
add_line(s,'omega_w/1','WheelPower/2'); add_line(s,'WheelPower/1','Efficiency/1');
add_line(s,'Efficiency/1','Pregen/1'); Simulink.BlockDiagram.arrangeSystem(s);
end

function buildEmb(mdl)
s=[mdl '/EMBPlant']; add_block('built-in/Subsystem',s);
add_block('simulink/Ports & Subsystems/In1',[s '/iq_cmd']);
add_block('simulink/Math Operations/Sum',[s '/CurrentError'],'Inputs','+-');
add_block('simulink/Math Operations/Gain',[s '/CurrentBandwidth'],'Gain','1/emb_current_tau');
add_block('simulink/Continuous/Integrator',[s '/MotorCurrent'],'LimitOutput','on', ...
    'LowerSaturationLimit','-emb_Imax','UpperSaturationLimit','emb_Imax');
add_block('simulink/Math Operations/Gain',[s '/MotorTorque'],'Gain','emb_Kt');
add_block('simulink/Math Operations/Sum',[s '/TorqueBalance'],'Inputs','+---');
add_block('simulink/Math Operations/Gain',[s '/InverseInertia'],'Gain','1/emb_J');
add_block('simulink/Continuous/Integrator',[s '/MotorSpeed']);
add_block('simulink/Continuous/Integrator',[s '/MotorAngle'],'LimitOutput','on', ...
    'LowerSaturationLimit','0','UpperSaturationLimit','emb_theta_max');
add_block('simulink/Math Operations/Gain',[s '/ViscousFriction'],'Gain','emb_viscous');
add_block('simulink/User-Defined Functions/Fcn',[s '/SmoothCoulombFriction'], ...
    'Expr','emb_friction*tanh(u/emb_friction_speed)');
add_block('simulink/Math Operations/Gain',[s '/ScrewDisplacement'],'Gain','emb_alpha');
add_block('simulink/Math Operations/Bias',[s '/SubtractClearance'],'Bias','-emb_gap');
add_block('simulink/Discontinuities/Saturation',[s '/ContactCompression'], ...
    'LowerLimit','0','UpperLimit','contact_delta(end)');
add_block('simulink/Lookup Tables/1-D Lookup Table',[s '/ContactForceTable'], ...
    'BreakpointsForDimension1','contact_delta','Table','contact_force', ...
    'InterpMethod','Linear point-slope','ExtrapMethod','Clip');
add_block('simulink/Math Operations/Gain',[s '/ReflectedLoadTorque'],'Gain','emb_alpha');
add_block('simulink/Math Operations/Gain',[s '/TwoPadBrakeTorque'],'Gain','emb_torque_per_force');
out={'Temb','Fc','theta_e','omega_e','iq'};
for k=1:5
    add_block('simulink/Ports & Subsystems/Out1',[s '/' out{k}],'Port',num2str(k));
end
links={'iq_cmd/1','CurrentError/1';'MotorCurrent/1','CurrentError/2'; ...
    'CurrentError/1','CurrentBandwidth/1';'CurrentBandwidth/1','MotorCurrent/1'; ...
    'MotorCurrent/1','MotorTorque/1';'MotorTorque/1','TorqueBalance/1'; ...
    'TorqueBalance/1','InverseInertia/1';'InverseInertia/1','MotorSpeed/1'; ...
    'MotorSpeed/1','MotorAngle/1';'MotorSpeed/1','ViscousFriction/1'; ...
    'MotorSpeed/1','SmoothCoulombFriction/1';'ViscousFriction/1','TorqueBalance/3'; ...
    'SmoothCoulombFriction/1','TorqueBalance/4';'MotorAngle/1','ScrewDisplacement/1'; ...
    'ScrewDisplacement/1','SubtractClearance/1';'SubtractClearance/1','ContactCompression/1'; ...
    'ContactCompression/1','ContactForceTable/1';'ContactForceTable/1','ReflectedLoadTorque/1'; ...
    'ReflectedLoadTorque/1','TorqueBalance/2';'ContactForceTable/1','TwoPadBrakeTorque/1'; ...
    'TwoPadBrakeTorque/1','Temb/1';'ContactForceTable/1','Fc/1'; ...
    'MotorAngle/1','theta_e/1';'MotorSpeed/1','omega_e/1';'MotorCurrent/1','iq/1'};
layout={
    'iq_cmd',[30 140 60 160];'CurrentError',[110 130 140 170];
    'CurrentBandwidth',[180 120 250 180];'MotorCurrent',[290 120 330 180];
    'MotorTorque',[380 120 450 180];'TorqueBalance',[510 130 540 170];
    'InverseInertia',[590 120 660 180];'MotorSpeed',[710 120 750 180];
    'MotorAngle',[810 120 850 180];'ScrewDisplacement',[900 120 990 180];
    'SubtractClearance',[1030 125 1090 175];'ContactCompression',[1130 125 1190 175];
    'ContactForceTable',[1230 115 1340 185];'TwoPadBrakeTorque',[1410 120 1500 180];
    'ReflectedLoadTorque',[1230 350 1340 400];'ViscousFriction',[710 410 800 460];
    'SmoothCoulombFriction',[590 500 730 550];
    'Temb',[1550 140 1580 160];'Fc',[1370 270 1400 290];
    'theta_e',[810 270 840 290];'omega_e',[710 320 740 340];'iq',[290 270 320 290]};
for k=1:size(layout,1), set_param([s '/' layout{k,1}],'Position',layout{k,2}); end
for k=1:size(links,1), add_line(s,links{k,1},links{k,2},'autorouting','on'); end
a=Simulink.Annotation(s,sprintf(['Park 2016, Eqs. 8,9,13.\n' ...
    'J*domega/dt = Kt*iq - alpha*Fc - b*omega - Tc*tanh(omega/ws)\n' ...
    'delta = max(alpha*theta-gap,0); Temb = 2*mu_pad*r_eff*Fc\n' ...
    'Replace contact_delta/contact_force with a measured or COMSOL curve.']));
a.Position=[20 20];
end

function buildVehicle(mdl)
s=[mdl '/QuarterVehicleWheel']; add_block('built-in/Subsystem',s);
in={'Fx','Tregen','Temb','d_raw'};
for k=1:4, add_block('simulink/Ports & Subsystems/In1',[s '/' in{k}],'Port',num2str(k)); end
algorithm(s,'NewtonEquations',{'Fx','Tregen','Temb','v','omega_w','d_raw'}, ...
    {'a_x','angular_accel'},'[m_q r_w J_w v_stop]','brake_vehicle_accel',{},false);
add_block('simulink/Continuous/Integrator',[s '/VehicleSpeed'],'InitialCondition','v0', ...
    'LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf');
add_block('simulink/Continuous/Integrator',[s '/WheelSpeed'],'InitialCondition','v0/r_w', ...
    'LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf');
add_block('simulink/Continuous/Integrator',[s '/Distance']);
out={'v','omega_w','distance','accel'};
for k=1:4, add_block('simulink/Ports & Subsystems/Out1',[s '/' out{k}],'Port',num2str(k)); end
links={'Fx/1','NewtonEquations/1';'Tregen/1','NewtonEquations/2';'Temb/1','NewtonEquations/3'; ...
    'VehicleSpeed/1','NewtonEquations/4';'WheelSpeed/1','NewtonEquations/5'; ...
    'd_raw/1','NewtonEquations/6';'NewtonEquations/1','VehicleSpeed/1'; ...
    'NewtonEquations/2','WheelSpeed/1';'VehicleSpeed/1','Distance/1'; ...
    'VehicleSpeed/1','v/1';'WheelSpeed/1','omega_w/1';'Distance/1','distance/1';'NewtonEquations/1','accel/1'};
for k=1:size(links,1), add_line(s,links{k,1},links{k,2}); end
Simulink.BlockDiagram.arrangeSystem(s);
end

function buildMetrics(mdl)
s=[mdl '/Metrics']; add_block('built-in/Subsystem',s);
in={'v','omega_w','distance','accel','d_ref','Treq','B','Tregen','Temb','lambda', ...
    'Fc','iq','omega_e','theta_e','Tregen_max','Pregen','mu_peak','abs_active','d_raw','Fc_ref','Fx'};
for k=1:numel(in), add_block('simulink/Ports & Subsystems/In1',[s '/' in{k}],'Port',num2str(k)); end
add_block('simulink/Signal Routing/Mux',[s '/MotorSignals'],'Inputs','2');
add_block('simulink/User-Defined Functions/Fcn',[s '/EMBElectricalPower'], ...
    'Expr','0.5*(emb_Kt*u(1)*u(2)+abs(emb_Kt*u(1)*u(2)))/emb_drive_eta+emb_copper_R*u(1)^2');
add_block('simulink/Math Operations/Sum',[s '/NetBatteryPower'],'Inputs','+-');
add_block('simulink/Continuous/Integrator',[s '/NetEnergyJ']);
add_block('simulink/Continuous/Integrator',[s '/RegenEnergyJ']);
add_block('simulink/Math Operations/Gain',[s '/EnergyToSOC'], ...
    'Gain','1/(battery_voltage*battery_Ah*3600)');
add_block('simulink/Math Operations/Bias',[s '/InitialSOC'],'Bias','soc0');
add_block('simulink/Ports & Subsystems/Out1',[s '/SOC']);
add_line(s,'iq/1','MotorSignals/1'); add_line(s,'omega_e/1','MotorSignals/2');
add_line(s,'MotorSignals/1','EMBElectricalPower/1');
add_line(s,'Pregen/1','NetBatteryPower/1'); add_line(s,'EMBElectricalPower/1','NetBatteryPower/2');
add_line(s,'NetBatteryPower/1','NetEnergyJ/1'); add_line(s,'Pregen/1','RegenEnergyJ/1');
add_line(s,'NetEnergyJ/1','EnergyToSOC/1'); add_line(s,'EnergyToSOC/1','InitialSOC/1');
add_line(s,'InitialSOC/1','SOC/1');
add_block('simulink/Signal Routing/Mux',[s '/LogSignals'],'Inputs','26');
for k=1:numel(in), add_line(s,[in{k} '/1'],['LogSignals/' num2str(k)]); end
extra={'NetBatteryPower','EMBElectricalPower','NetEnergyJ','RegenEnergyJ','InitialSOC'};
for k=1:5, add_line(s,[extra{k} '/1'],['LogSignals/' num2str(21+k)]); end
add_block('simulink/Sinks/To Workspace',[s '/BrakeLog'],'VariableName','BrakeLog', ...
    'SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','log_dt');
add_line(s,'LogSignals/1','BrakeLog/1');
add_block('simulink/Sinks/Scope',[s '/InspectSignals'],'NumInputPorts','1');
add_line(s,'LogSignals/1','InspectSignals/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function publish(mdl,block,tags)
pos=get_param([mdl '/' block],'Position'); n=numel(tags);
for k=1:n
    y=pos(2)+(pos(4)-pos(2))*k/(n+1);
    g=[mdl '/send_' tags{k}];
    add_block('simulink/Signal Routing/Goto',g,'GotoTag',tags{k}, ...
        'TagVisibility','global','IconDisplay','Tag','ShowName','off', ...
        'Position',[pos(3)+10 y-8 pos(3)+90 y+8]);
    add_line(mdl,[block '/' num2str(k)],['send_' tags{k} '/1']);
end
end

function subscribe(mdl,block,tags)
pos=get_param([mdl '/' block],'Position'); n=numel(tags);
for k=1:n
    y=pos(2)+(pos(4)-pos(2))*k/(n+1);
    name=['read_' block '_' tags{k}];
    add_block('simulink/Signal Routing/From',[mdl '/' name],'GotoTag',tags{k}, ...
        'IconDisplay','Tag and signal name','ShowName','off', ...
        'Position',[pos(1)-100 y-8 pos(1)-10 y+8]);
    add_line(mdl,[name '/1'],[block '/' num2str(k)]);
end
end
