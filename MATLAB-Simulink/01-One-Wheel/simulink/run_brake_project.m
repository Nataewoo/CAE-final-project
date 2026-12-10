function summary = run_brake_project()
% Run the ten initial comparisons. Open CAE_SingleWheelBrake.slx for inspection.
folder=fileparts(mfilename('fullpath')); addpath(folder);
mdl='CAE_SingleWheelBrake';
modelFile=fullfile(folder,[mdl '.slx']);
if ~isfile(modelFile), build_brake_model(); end
load_system(modelFile);
outdir=fullfile(folder,'results');
if ~isfolder(outdir), mkdir(outdir); end
cases=struct('name',{},'scenario',{},'smooth',{},'blend',{},'abs',{});
cases(1)=struct('name','Lift_basic','scenario',1,'smooth',0,'blend',0,'abs',1);
cases(2)=struct('name','Lift_comfort','scenario',1,'smooth',1,'blend',1,'abs',2);
variants={'A','B','C','D'};
for scenario=2:3
    for variant=1:4
        prefix='RegenLoss'; if scenario==3, prefix='LowMu'; end
        cases(end+1)=struct('name',[prefix '_' variants{variant}], ...
            'scenario',scenario,'smooth',1,'blend',mod(variant,2)==0, ...
            'abs',1+(variant>=3));
    end
end
logs=cell(numel(cases),1); rows=cell(numel(cases),1);
for k=1:numel(cases)
    p=brake_parameters();
    p.scenario=cases(k).scenario; p.comfort_enabled=cases(k).smooth;
    p.blend_enabled=cases(k).blend; p.abs_mode=cases(k).abs;
    if p.scenario==2, p.v0=60/3.6; end
    if p.scenario>=3, p.v0=80/3.6; end
    setParameters(mdl,p);
    fprintf('Running %s ...\n',cases(k).name);
    result=sim(mdl);
    series=result.get('BrakeLog');
    signals=array2table(squeeze(series.Data),'VariableNames',brake_log_names());
    signals=addvars(signals,series.Time,'Before',1,'NewVariableNames','time');
    assert(all(isfinite(signals{:,:}),'all'),'Non-finite signal in %s.',cases(k).name);
    assert(min(signals.v)>-1e-8 && min(signals.omega_w)>-1e-8,'Negative speed.');
    assert(max(signals.Fc)<=p.emb_Fmax+1,'Clamp force exceeds its physical limit.');
    assert(max(signals.Tregen-signals.Tregen_max)<1,'Regeneration exceeds its instantaneous cap.');
    [row,signals]=measure(signals,p,cases(k).name);
    rows{k}=row;
    logs{k}=signals;
    fprintf('  stop %.3f s, %.2f m; jerk %.2f m/s^3; net %.3f Wh\n', ...
        row.StopTime_s,row.StopDistance_m,row.PeakJerk_mps3,row.NetEnergy_Wh);
end
summary=struct2table(vertcat(rows{:}));
summary.EnergyRatio=nan(height(summary),1);
summary.EnergyRatio(1:2)=summary.NetEnergy_Wh(1:2)/summary.NetEnergy_Wh(1);
summary.EnergyRatio(3:6)=summary.NetEnergy_Wh(3:6)/summary.NetEnergy_Wh(3);
summary.EnergyRatio(7:10)=summary.NetEnergy_Wh(7:10)/summary.NetEnergy_Wh(7);
writetable(summary,fullfile(outdir,'metrics.csv'));
writetable(logs{2},fullfile(outdir,'lift_comfort_signals.csv'));
save(fullfile(outdir,'simulation_results.mat'),'logs','cases','summary');
plot_brake_results(logs,cases,outdir);
setParameters(mdl,brake_parameters());
save_system(mdl,modelFile);
disp(summary);
end

function setParameters(mdl,p)
ws=get_param(mdl,'ModelWorkspace'); names=fieldnames(p);
for k=1:numel(names), assignin(ws,names{k},p.(names{k})); end
end

function [row,s]=measure(s,p,name)
dt=median(diff(s.time));
window=max(3,2*floor(0.020/dt/2)+1);
s.jerk=gradient(movmean(s.accel,window),s.time);
first=find(s.time>=0.5,1);
stop=find(s.time>0.5 & s.v<=0.1,1);
assert(~isempty(stop),'The vehicle did not stop within the test duration.');
valid=s.time>=0.5 & s.time<=s.time(stop) & s.v>0.2;
slipvalid=valid & s.v>p.v_abs_off & s.d_raw>=4;
idx=first:stop;
Terror=s.Tregen+s.Temb-s.B;
row.Case=name;
row.StopTime_s=s.time(stop)-0.5;
row.StopDistance_m=s.distance(stop)-s.distance(first);
row.PeakJerk_mps3=max(abs(s.jerk(valid)));
row.RMSJerk_mps3=sqrt(mean(s.jerk(valid).^2));
row.DecelRMSE_mps2=sqrt(mean((-s.accel(valid)-s.d_ref(valid)).^2));
row.TorqueRMSE_Nm=sqrt(mean(Terror(valid).^2));
row.TorqueDeficit_Nms=trapz(s.time(idx),max(-Terror(idx),0));
row.TorqueExcess_Nms=trapz(s.time(idx),max(Terror(idx),0));
row.SlipRMSE=nan;
if any(slipvalid), row.SlipRMSE=sqrt(mean((s.lambda(slipvalid)-p.lambda_target).^2)); end
row.WheelLock_s=sum(s.lambda(idx)>=0.95 & s.v(idx)>p.v_abs_off)*dt;
row.GrossEnergy_Wh=(s.Eregen_J(stop)-s.Eregen_J(first))/3600;
row.NetEnergy_Wh=(s.Enet_J(stop)-s.Enet_J(first))/3600;
row.EMBElectrical_Wh=trapz(s.time(idx),s.Pemb(idx))/3600;
initial=0.5*p.m_q*s.v(first)^2+0.5*p.J_w*s.omega_w(first)^2;
final=0.5*p.m_q*s.v(stop)^2+0.5*p.J_w*s.omega_w(stop)^2;
brakeWork=trapz(s.time(idx),(s.Tregen(idx)+s.Temb(idx)).*s.omega_w(idx));
slipWork=trapz(s.time(idx),s.Fx(idx).*(s.v(idx)-p.r_w*s.omega_w(idx)));
row.EnergyBalanceError_pct=100*abs(initial-final-brakeWork-slipWork)/max(initial,1);
assert(row.EnergyBalanceError_pct<2,'Mechanical energy balance error exceeds 2%%.');
end

