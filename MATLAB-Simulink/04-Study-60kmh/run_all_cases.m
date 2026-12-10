function run_all_cases()
%RUN_ALL_CASES  Strong-braking comparison, 4 cases: A-09, B-09, A-02, B-02.
%   60 km/h, target deceleration 4.0 m/s^2, SOC0 50 %, common blending ON,
%   uniform road mu on all four wheels (P.low_mu_validation = false).
%   One simulation of CAE_BlendCompare_Clean runs A and B side by side, so the
%   script simulates twice (mu = 0.9 and mu = 0.2) and post-processes 4 cases.
%   Outputs: results/strong_brake_<time>/
%     AB_metrics.csv, figures/Fig1_*, figures/Fig2_* (PNG 300 dpi + FIG),
%     raw/raw_histories_mu*.mat, raw/<case>_raw_history.csv,
%     raw/AB_interaction_checks.csv, comsol/<case>_<wheel>_comsol.csv, run_log.txt

here      = fileparts(mfilename('fullpath'));
model     = 'CAE_BlendCompare_Clean';
modelFile = fullfile(here,[model '.slx']);
assert(isfile(modelFile),'Model not found. Run build_common_blend_model first.');
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
D.root   = fullfile(here,'results',['strong_brake_' stamp]);
D.fig    = fullfile(D.root,'figures');
D.raw    = fullfile(D.root,'raw');
D.comsol = fullfile(D.root,'comsol');
c = struct2cell(D);
for i = 1:numel(c), mkdir(c{i}); end
diary(fullfile(D.root,'run_log.txt'));
cleanDiary = onCleanup(@() diary('off'));
cleanCase  = onCleanup(@() evalin('base','clear BC_CASE'));
fprintf('run_all_cases  %s\nOutput: %s\n',char(datetime('now')),D.root);

% Use only this folder's parameter file (avoid shadowing by original_metrics).
cd(here);
others = which('brake_compare_parameters','-all');
onPath = strsplit(path,pathsep);
for i = 1:numel(others)
    d = fileparts(others{i});
    if ~strcmpi(d,here) && any(strcmpi(onPath,d)), rmpath(d); end
end
addpath(here,'-begin');
if bdIsLoaded(model) && ~strcmpi(get_param(model,'FileName'),modelFile)
    close_system(model,0);
end
load_system(modelFile);

mus  = [0.9 0.2];
mtag = {'09','02'};
info = {'Hydraulic','Rule-based ABS';'EMB','Continuous slip PI ABS'};
metrics = table();
checks  = table();
for i = 1:2
    BC_CASE = struct('road_mu',mus(i),'low_mu_validation',false,'blend_enabled',true, ...
        'export_enabled',false,'open_scope',false);
    assignin('base','BC_CASE',BC_CASE);
    fprintf('\n=== road mu = %.1f : simulating A and B ===\n',mus(i));
    tic;
    so = sim(model,'ReturnWorkspaceOutputs','on');
    fprintf('  simulation time %.1f s\n',toc);
    P = evalin('base','P');
    assert(abs(P.road_mu-mus(i))<1e-12 && P.blend_active && ~P.low_mu_validation && P.rear_patch_factor==1, ...
        'Case parameters were not applied.');
    assert(abs(P.v0-60/3.6)<1e-12 && P.demand_decel==4 && P.soc0==0.5,'Test condition mismatch.');
    fprintf('  v0 %.2f km/h | target %.1f m/s^2 | mu %.2f | stop time %.1f s | preview %.3f s | lead %.3f s\n', ...
        3.6*P.v0,P.demand_decel,P.road_mu,P.stop_time,P.blend_preview_active_s,P.blend_regen_lead_active_s);
    logs = so.get('BlendSignals');
    R = cell(1,2);
    for k = 1:2
        L = char('A'+k-1);
        R{k} = extract_run(P,so.get([L '_log']),logs,L);
        R{k}.case = sprintf('%s-%s',L,mtag{i});
        [R{k},M,C] = evaluate_run(P,R{k},info(k,:));
        metrics = [metrics; M]; %#ok<AGROW>
        checks  = [checks;  C]; %#ok<AGROW>
        fprintf('  %s: stop %s at %.2f s, distance %.2f m, ABS active %.2f s\n',R{k}.case, ...
            mat2str(C.Stopped),M.StoppingTime_s,M.StoppingDistance_m,M.ABSactive_s);
    end
    plot_overall(P,R,D.fig,mtag{i});
    plot_blending(P,R,D.fig,mtag{i});
    save_raw(P,R,so,D.raw,mtag{i});
    save_comsol(P,R,D.comsol);
    fprintf('  saved figures, raw histories and COMSOL files for mu %.1f\n',mus(i));
end
writetable(metrics,fullfile(D.root,'AB_metrics.csv'));
writetable(checks,fullfile(D.raw,'AB_interaction_checks.csv'));
fprintf('\n===== Metrics =====\n'); disp(metrics);
fprintf('\n===== ABS / blending interaction checks =====\n'); disp(checks);
fprintf('Done. Results in %s\n',D.root);
assignin('base','StrongBrakeResultsFolder',D.root);
end

% ------------------------------------------------------------------------
function R = extract_run(P,ts,logs,L)
t = ts.Time(:);
y = reshape(ts.Data,numel(t),[]);
c = @(n) find(strcmp(P.columns,n));
g = @(n) cellfun(@(w) c([n '_' w]),P.wheels);
R.label = L; R.t = t; R.y = y;
R.v = y(:,c('v_mps')); R.a = y(:,c('accel_raw_mps2')); R.dref = y(:,c('dref_mps2'));
R.jerk = y(:,c('jerk_filtered_mps3')); R.x = y(:,c('distance_m')); R.Ewh = y(:,c('recovered_Wh'));
R.Treq = y(:,c('Trequest_Nm')); R.Tact = y(:,c('Tactual_Nm'));
R.Tf = y(:,g('Tfriction_Nm')); R.Tr = y(:,g('Tregen_Nm')); R.Fc = y(:,g('Fclamp_N'));
R.omega = y(:,g('omega_radps')); R.slip = y(:,g('slip')); R.abs = y(:,g('ABSactive'))>0.5;
R.Treq_w = y(:,g('Trequest_wheel_Nm')); R.stand = y(:,c('standstill'))>0.5;
% Controller signals (signal logging). Budget = ABS-allowed braking torque per wheel.
R.Tabs = [sig(logs,[L '_FL_Budget'],t) sig(logs,[L '_FR_Budget'],t) ...
          sig(logs,[L '_RL_Budget'],t) sig(logs,[L '_RR_Budget'],t)];
R.TfCmd = sig(logs,[L '_FrictionCmd'],t);
R.AxleCmd = sig(logs,[L '_AxleCmd'],t);
R.SharedPreview = sig(logs,[L '_SharedPreview'],t);
nm = {'TfRef','TfFilt','TfShaped','TfPred','TrCmd'};
for i = 1:numel(nm)
    R.(nm{i}) = [sig(logs,[L '_RL_' nm{i}],t) sig(logs,[L '_RR_' nm{i}],t)];
end
R.Pfric = abs(R.Tf.*R.omega);              % pad-disc friction power per wheel [W]
R.Efric_w = cumtrapz(t,R.Pfric);           % cumulative friction energy per wheel [J]
end

function x = sig(logs,name,t)
e = logs.get(name);
if isempty(e), error('Logged signal "%s" not found.',name); end
if isa(e,'Simulink.SimulationData.Dataset'), e = e.get(1); end
v = e.Values;
tt = v.Time(:);
d = squeeze(v.Data);
if size(d,1)~=numel(tt), d = d.'; end
[tt,ix] = unique(tt,'last');
d = double(d(ix,:));
x = interp1(tt,d,min(max(t,tt(1)),tt(end)),'previous');
end

% ------------------------------------------------------------------------
function [R,M,C] = evaluate_run(P,R,info)
t = R.t;
on = find(t>=P.input_time,1);
iStopV = find(t>P.input_time & R.v<=P.stop_capture_v,1);
iStand = find(t>=P.input_time & R.stand,1);
if isempty(iStand), iStand = iStopV; end
stopped = ~isempty(iStand);
if stopped, iLast = iStand; else, iLast = numel(t); warning('%s did not stop.',R.case); end
if isempty(iStopV), iStopV = iLast; end
rearMin = P.r_w*min(R.omega(:,3:4),[],2);
iS = find(t>=P.input_time & rearMin<=P.fade_end,1);
iE = find(t>=P.input_time & rearMin<=P.fade_start,1);
whole = (on:iLast)';
blend = [];
if ~isempty(iS) && ~isempty(iE) && iE>iS, blend = (iS:iE)'; end
R.iOn = on; R.iLast = iLast; R.iStopV = iStopV; R.stopped = stopped;
R.blendStart = NaN; R.blendEnd = NaN;
if ~isempty(blend), R.blendStart = t(iS); R.blendEnd = t(iE); end
R.Tallow = sum(R.Tabs,2);

decErr = -R.a - R.dref;
eDrv = R.Tact - R.Treq;
eAbs = R.Tact - R.Tallow;
M = table(string(R.case),P.road_mu,string(info{1}),string(info{2}),'VariableNames', ...
    {'Case','RoadMu','BrakeSystem','ABS'});
M.MaxAbsJerk_Whole_mps3 = wmax(whole,R.jerk);
M.MaxAbsJerk_Blend_mps3 = wmax(blend,R.jerk);
M.RMSJerk_Whole_mps3 = wrms(t,whole,R.jerk);
M.RMSJerk_Blend_mps3 = wrms(t,blend,R.jerk);
M.DecelRMSE_Whole_mps2 = wrms(t,whole,decErr);
M.DecelRMSE_Blend_mps2 = wrms(t,blend,decErr);
M.TorqueRMSE_vsDriver_Whole_Nm = wrms(t,whole,eDrv);
M.TorqueRMSE_vsDriver_Blend_Nm = wrms(t,blend,eDrv);
M.TorqueRMSE_vsABS_Whole_Nm = wrms(t,whole,eAbs);
M.TorqueRMSE_vsABS_Blend_Nm = wrms(t,blend,eAbs);
act = R.abs(whole,:);
s = R.slip(whole,:);
if any(act(:))
    e = s(act) - P.lambda_target;
    M.SlipRMSE_ABSactive = string(sprintf('%.5f',sqrt(mean(e.^2))));
else
    M.SlipRMSE_ABSactive = "N/A";
end
M.ABSactive_s = trapz(t(whole),double(any(act,2)));
M.StoppingDistance_m = R.x(iStopV) - R.x(on);
M.StoppingTime_s = t(iStopV) - P.input_time;
M.MeanDecel_mps2 = (R.v(on) - R.v(iStopV))/max(t(iStopV)-t(on),eps);
M.RecoveredEnergy_Wh = R.Ewh(iLast) - R.Ewh(on);
M.SOCIncrease_pctp = 100*M.RecoveredEnergy_Wh/(P.battery_energy_J/3600);
M.FrictionEnergy_J = trapz(t(whole),sum(R.Pfric(whole,:),2));
M.BlendStart_s = R.blendStart;
M.BlendEnd_s = R.blendEnd;

% ---- ABS / blending interaction checks (stored, no extra figure) ----
mv = whole(~R.stand(whole));                         % moving samples of the braking window
C = table(string(R.case),stopped,'VariableNames',{'Case','Stopped'});
C.ShapedMinusTfRef_max_Nm = max(R.TfShaped(mv,:)-R.TfRef(mv,:),[],'all');      % shaping never exceeds current Tf_ref
C.TfCmdMinusTabs_max_Nm = max(R.TfCmd(mv,:)-R.Tabs(mv,:),[],'all');           % friction command <= ABS budget
C.TfPredPlusTrCmdMinusTabs_max_Nm = max(R.TfPred(mv,:)+R.TrCmd(mv,:)-R.Tabs(mv,3:4),[],'all');
cmdSum = R.TfCmd(:,3:4) + R.AxleCmd/2 - R.Tabs(:,3:4);                     % commanded friction + commanded regen
C.RearCmdSumMinusTabs_max_Nm = max(cmdSum(mv,:),[],'all');
C.RearCmdSumMinusTabs_int_Nms = sum(trapz(t(mv),max(cmdSum(mv,:),0)));
actEx = R.Tf + R.Tr - R.Tabs;                                               % actual minus ABS budget per wheel
C.ActualMinusTabs_max_Nm = max(actEx(mv,:),[],'all');
C.ActualMinusTabs_int_Nms = sum(trapz(t(mv),max(actEx(mv,:),0)));
C.ActualMinusTabs_ABSactive_max_Nm = maxmask(actEx(mv,:),R.abs(mv,:));
C.RegenRLminusRR_max_Nm = max(abs(R.Tr(mv,3)-R.Tr(mv,4)));
C.RegenActual_max_Nm = max(sum(R.Tr(mv,:),2));
C.ABSentries_FL_FR_RL_RR = string(mat2str(sum(diff(R.abs(whole,:))>0,1)));
C.ABSactive_s_FL_FR_RL_RR = string(mat2str(round(trapz(t(whole),double(R.abs(whole,:))),3)));
C.TfCmdReversals_perABSs = reversal_rate(t,R.TfCmd(whole,:),R.abs(whole,:));
C.MaxSlip = max(R.slip(whole,:),[],'all');
C.PeakDecel_mps2 = max(-R.a(whole));
ns = find(t>=t(iLast)-P.near_stop_before_s & t<=t(iLast)+P.near_stop_after_s);
C.NearStop_maxAbsJerk_mps3 = wmax(ns,R.jerk);
ps = find(t>t(iLast)+P.near_stop_after_s);
C.PostStop_maxAbsJerk_mps3 = wmax(ps,R.jerk);
C.PostStop_maxSpeed_mps = wmax(ps,R.v);
C.PostStop_maxOmega_radps = wmax(ps,max(R.omega,[],2));
ratio = R.Tf(mv,:) - P.emb_torque_per_force*R.Fc(mv,:);
dev = abs(ratio(R.Fc(mv,:)>100));                                  % Fc = one-face clamp force
if isempty(dev), C.Tf_minus_2muRFc_max_Nm = NaN; else, C.Tf_minus_2muRFc_max_Nm = max(dev); end
end

function v = wmax(ix,x)
if numel(ix)<1, v = NaN; else, v = max(abs(x(ix))); end
end

function v = wrms(t,ix,x)
if numel(ix)<2, v = NaN; else, v = sqrt(trapz(t(ix),x(ix).^2)/(t(ix(end))-t(ix(1)))); end
end

function v = maxmask(x,m)
if any(m(:)), v = max(x(m)); else, v = NaN; end
end

function r = reversal_rate(t,T,act)
% Direction reversals of the friction command during ABS activity [1/s].
dt = median(diff(t));
n = 0; tot = 0;
for w = 1:size(T,2)
    ix = find(act(:,w));
    if numel(ix)<3, continue; end
    tot = tot + numel(ix)*dt;
    d = diff(T(ix,w));
    d = d(abs(d)>1e-3);
    n = n + sum(diff(sign(d))~=0);
end
if tot>0, r = n/tot; else, r = NaN; end
end

% ------------------------------------------------------------------------
function plot_overall(P,R,folder,tag)
colors = [0 0.447 0.741;0.85 0.325 0.098];
fig = figure('Visible','off','Color','w','Position',[80 80 1600 1100], ...
    'Name',sprintf('Figure 1 | Overall braking | mu %.1f',P.road_mu),'NumberTitle','off');
tl = tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
titles = {'Vehicle Velocity','Target / Actual Deceleration','Longitudinal Jerk', ...
    'Wheel Slip Ratio','Recovered Energy & SOC (gross)','Cumulative Friction Energy (4 wheels)'};
units = {'km/h','m/s^2','m/s^3','Slip ratio','Wh','kJ'};
tStop = max(cellfun(@(r) r.t(r.iLast),R));
xl = [max(0,P.input_time-0.5) min(R{1}.t(end),tStop+1.0)];
ax5 = [];
for j = 1:6
    ax = nexttile(tl); hold(ax,'on');
    for k = 1:2
        r = R{k}; col = colors(k,:); L = r.label;
        switch j
            case 1
                plot(ax,r.t,3.6*r.v,'Color',col,'LineWidth',1.2,'DisplayName',L);
            case 2
                plot(ax,r.t,r.dref,'--','Color',col,'DisplayName',[L ' target']);
                plot(ax,r.t,-r.a,'Color',col,'LineWidth',1.1,'DisplayName',[L ' actual']);
            case 3
                plot(ax,r.t,r.jerk,'Color',col,'LineWidth',1.1,'DisplayName',L);
            case 4
                ls = {'-','--',':','-.'};
                for w = 1:4
                    plot(ax,r.t,r.slip(:,w),'Color',col,'LineStyle',ls{w},'DisplayName',[L ' ' P.wheels{w}]);
                end
            case 5
                plot(ax,r.t,r.Ewh,'Color',col,'LineWidth',1.2,'DisplayName',L);
            case 6
                plot(ax,r.t,sum(r.Efric_w,2)/1e3,'Color',col,'LineWidth',1.2,'DisplayName',L);
        end
    end
    if j==3, add_edges(ax,R,colors); end
    if j==4, yline(ax,P.lambda_target,'k--','Target (ABS active)','HandleVisibility','off'); end
    title(ax,titles{j}); ylabel(ax,units{j}); xlabel(ax,'Time [s]');
    grid(ax,'on'); legend(ax,'Location','best'); xlim(ax,xl);
    if j==5, ax5 = ax; end
end
yl = ylim(ax5); ylim(ax5,yl);
yyaxis(ax5,'right');
ylim(ax5,100*P.soc0 + 100*yl/(P.battery_energy_J/3600));
ylabel(ax5,'SOC [%]'); ax5.YAxis(2).Color = [0.3 0.3 0.3];
yyaxis(ax5,'left');
title(tl,sprintf(['Overall braking | 60 km/h, target 4.0 m/s^2, SOC_0 50%% | road \\mu = %.1f | ' ...
    'A: Hydraulic + rule ABS (blue)  B: EMB + slip PI ABS (orange) | dotted: handoff start/end'],P.road_mu));
save_fig(fig,fullfile(folder,sprintf('Fig1_Overall_mu%s',tag)));
end

function plot_blending(P,R,folder,tag)
colors = [0 0.447 0.741;0.85 0.325 0.098];
fig = figure('Visible','off','Color','w','Position',[80 80 1500 950], ...
    'Name',sprintf('Figure 2 | Low-speed blending | mu %.1f',P.road_mu),'NumberTitle','off');
tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
titles = {'Regenerative & Friction Braking Torque','Target / Actual Combined Braking Torque', ...
    'Target / Actual Deceleration','Longitudinal Jerk'};
units = {'N m','N m','m/s^2','m/s^3'};
st = cellfun(@(r) r.blendStart,R); en = cellfun(@(r) r.blendEnd,R);
if all(isfinite([st en]))
    xl = [min(st)-0.3, max(en)+0.6];
else
    xl = [P.input_time, max(cellfun(@(r) r.t(r.iLast),R))+0.3];
end
for j = 1:4
    ax = nexttile(tl); hold(ax,'on');
    for k = 1:2
        r = R{k}; col = colors(k,:); L = r.label;
        switch j
            case 1
                plot(ax,r.t,sum(r.Tr,2),'Color',col,'LineWidth',1.3,'DisplayName',[L ' regen (actual)']);
                plot(ax,r.t,sum(r.Tf,2),'--','Color',col,'LineWidth',1.3,'DisplayName',[L ' friction (actual)']);
            case 2
                plot(ax,r.t,r.Treq,'-.','Color',col,'DisplayName',[L ' driver request']);
                plot(ax,r.t,r.Tallow,':','Color',col,'LineWidth',1.2,'DisplayName',[L ' ABS-allowed']);
                plot(ax,r.t,r.Tact,'Color',col,'LineWidth',1.3,'DisplayName',[L ' actual']);
            case 3
                plot(ax,r.t,r.dref,'--','Color',col,'DisplayName',[L ' target']);
                plot(ax,r.t,-r.a,'Color',col,'LineWidth',1.2,'DisplayName',[L ' actual']);
            case 4
                plot(ax,r.t,r.jerk,'Color',col,'LineWidth',1.2,'DisplayName',L);
        end
    end
    add_edges(ax,R,colors);
    title(ax,titles{j}); ylabel(ax,units{j}); xlabel(ax,'Time [s]');
    grid(ax,'on'); legend(ax,'Location','best'); xlim(ax,xl); fit_ylim(ax,xl);
end
title(tl,sprintf(['Low-speed regen-friction handoff | rear wheel speed 5.0 \\rightarrow 1.5 m/s | road \\mu = %.1f | ' ...
    'dotted: A/B handoff start & end'],P.road_mu));
save_fig(fig,fullfile(folder,sprintf('Fig2_Blending_mu%s',tag)));
end

function add_edges(ax,R,colors)
for k = 1:2
    for e = [R{k}.blendStart R{k}.blendEnd]
        if isfinite(e), xline(ax,e,':','Color',colors(k,:),'LineWidth',1.3,'HandleVisibility','off'); end
    end
end
end

function fit_ylim(ax,xl)
h = findobj(ax,'Type','line');
lo = inf; hi = -inf;
for i = 1:numel(h)
    x = h(i).XData; y = h(i).YData;
    m = x>=xl(1) & x<=xl(2) & isfinite(y);
    if any(m), lo = min(lo,min(y(m))); hi = max(hi,max(y(m))); end
end
if isfinite(lo) && hi>lo
    pad = 0.08*(hi-lo); ylim(ax,[lo-pad hi+pad]);
end
end

function save_fig(fig,base)
set(fig,'CreateFcn','set(gcbo,''Visible'',''on'')');   % FIG opens visible
exportgraphics(fig,[base '.png'],'Resolution',300);
savefig(fig,[base '.fig']);
close(fig);
end

% ------------------------------------------------------------------------
function save_raw(P,R,so,folder,tag)
A_log = so.get('A_log'); %#ok<NASGU>
B_log = so.get('B_log'); %#ok<NASGU>
BlendSignals = so.get('BlendSignals'); %#ok<NASGU>
RA = rmfield(R{1},'y'); %#ok<NASGU>
RB = rmfield(R{2},'y'); %#ok<NASGU>
save(fullfile(folder,sprintf('raw_histories_mu%s.mat',tag)),'P','A_log','B_log','BlendSignals','RA','RB','-v7.3');
for k = 1:2
    tbl = array2table([R{k}.t R{k}.y],'VariableNames',[{'time_s'},P.columns]);
    writetable(tbl,fullfile(folder,[R{k}.case '_raw_history.csv']));
end
end

function save_comsol(P,R,folder)
for k = 1:2
    r = R{k};
    for w = 1:4
        tbl = table(r.t,r.omega(:,w),r.Tf(:,w),r.Fc(:,w),P.pad_radius*abs(r.omega(:,w)),r.Efric_w(:,w), ...
            'VariableNames',{'Time_s','WheelAngularVelocity_radps','FrictionBrakeTorque_Nm', ...
            'ClampingForce_N','PadDiscSlidingVelocity_mps','CumulativeFrictionEnergy_J'});
        writetable(tbl,fullfile(folder,sprintf('%s_%s_comsol.csv',r.case,P.wheels{w})));
    end
end
end
