function checks = verify_brake_project()
% Independent checks of step-size convergence, ABS necessity, and road transition.
folder=fileparts(mfilename('fullpath')); addpath(folder);
mdl='CAE_SingleWheelBrake'; load_system(fullfile(folder,[mdl '.slx']));
saved=load(fullfile(folder,'results','simulation_results.mat'),'logs');
baseline=saved.logs{2};
p=brake_parameters(); p.plant_dt=p.plant_dt/2;
half=runCase(mdl,p);
ib=find(baseline.time>0.5 & baseline.v<=0.1,1);
ih=find(half.time>0.5 & half.v<=0.1,1);
assert(~isempty(ih),'Half-step run failed to stop.');
distanceChange=100*abs(half.distance(ih)-baseline.distance(ib))/baseline.distance(ib);
energyChange=100*abs(half.Enet_J(ih)-baseline.Enet_J(ib))/baseline.Enet_J(ib);
window=21;
jerkHalf=gradient(movmean(half.accel,window),half.time);
valid=half.time>=0.5 & half.time<=half.time(ih) & half.v>0.2;
jb=max(abs(baseline.jerk(baseline.time>=0.5 & baseline.time<=baseline.time(ib) & baseline.v>0.2)));
jerkChange=100*abs(max(abs(jerkHalf(valid)))-jb)/jb;

p=brake_parameters(); p.scenario=3; p.v0=80/3.6;
p.abs_mode=0; p.stop_time=4;
noABS=runCase(mdl,p);
noABSLock=sum(noABS.lambda>=0.95 & noABS.v>p.v_abs_off)*p.log_dt;

p=brake_parameters(); p.scenario=4; p.v0=80/3.6;
transition=runCase(mdl,p);
it=find(transition.time>0.5 & transition.v<=0.1,1);
assert(~isempty(it),'Road-transition run failed to stop.');
transitionLock=sum(transition.lambda>=0.95 & transition.v>p.v_abs_off)*p.log_dt;
checks=table( ...
    {'HalfStepDistance';'HalfStepNetEnergy';'HalfStepPeakJerk';'NoABSLockObserved';'RoadTransitionLock'}, ...
    [distanceChange;energyChange;jerkChange;noABSLock;transitionLock], ...
    {'percent';'percent';'percent';'second';'second'}, ...
    [distanceChange<1;energyChange<1;jerkChange<2;noABSLock>0.1;transitionLock<0.1], ...
    'VariableNames',{'Check','Value','Unit','Pass'});
writetable(checks,fullfile(folder,'results','validation.csv'));
writetable(transition,fullfile(folder,'results','road_transition_signals.csv'));
save(fullfile(folder,'results','validation_runs.mat'),'half','noABS','transition','checks');
disp(checks);
assert(all(checks.Pass),'A physical or convergence check failed.');

ws=get_param(mdl,'ModelWorkspace'); p=brake_parameters(); names=fieldnames(p);
for k=1:numel(names), assignin(ws,names{k},p.(names{k})); end
save_system(mdl);
set_param(mdl,'ZoomFactor','FitSystem');
print(['-s' mdl],'-dpng','-r100',fullfile(folder,'model_overview.png'));
print(['-s' mdl '/EMBPlant'],'-dpng','-r120',fullfile(folder,'emb_plant.png'));
end

function signals=runCase(mdl,p)
ws=get_param(mdl,'ModelWorkspace'); names=fieldnames(p);
for k=1:numel(names), assignin(ws,names{k},p.(names{k})); end
fprintf('Verification scenario %d, ABS %d, step %.6f s\n',p.scenario,p.abs_mode,p.plant_dt);
result=sim(mdl); s=result.get('BrakeLog');
signals=array2table(squeeze(s.Data),'VariableNames',brake_log_names());
signals=addvars(signals,s.Time,'Before',1,'NewVariableNames','time');
assert(all(isfinite(signals{:,:}),'all'),'Non-finite verification signal.');
end
