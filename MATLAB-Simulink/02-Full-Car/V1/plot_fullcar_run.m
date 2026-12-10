function fig = plot_fullcar_run(out, exportFile)
% Use the SimulationOutput available as "out" after pressing Run.
if nargin < 1
    out = evalin('base','out');
end
if nargin < 2
    exportFile = '';
end
v = out.motion;
blend = out.blend;
bat = out.battery;
mdl = 'CAE_FullCarBrake';
load_system(fullfile(fileparts(mfilename('fullpath')),[mdl '.slx']));
p = evalin(get_param(mdl,'ModelWorkspace'),'fc');
speed = v.Data(:,1);
fadeIndex = find(v.Time > p.pedal_time & speed <= p.fade_end,1);
stopIndex = find(v.Time > p.pedal_time & speed <= p.v_stop,1);
events = [p.lift_time p.pedal_time];
labels = {'Lift-off','Brake pedal'};
if ~isempty(fadeIndex)
    events(end+1) = v.Time(fadeIndex);
    labels{end+1} = 'Low speed';
end
if ~isempty(stopIndex)
    events(end+1) = v.Time(stopIndex);
    labels{end+1} = 'Stop';
end

fig = figure('Name','Full-car braking sequence','Color','w','Position',[100 100 1200 760]);
set(fig,'DefaultAxesColor','w','DefaultAxesXColor',[0.13 0.17 0.22], ...
    'DefaultAxesYColor',[0.13 0.17 0.22],'DefaultTextColor',[0.13 0.17 0.22], ...
    'DefaultLegendColor','w','DefaultLegendTextColor',[0.13 0.17 0.22], ...
    'DefaultAxesColorOrder',[0.12 0.36 0.72; 0.82 0.29 0.11; 0.12 0.51 0.35]);
layout = tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
title(layout,'Full-car braking | accelerator release to stop','Color',[0.13 0.17 0.22]);
ax(1) = nexttile(layout);
plot(v.Time,3.6*speed,'LineWidth',1.5); ylabel('Vehicle speed (km/h)');
ax(2) = nexttile(layout);
plot(v.Time,[-v.Data(:,2), v.Data(:,4)+v.Data(:,5)],'LineWidth',1.35);
ylabel('Deceleration (m/s^2)'); legend('Actual','Requested','Location','best');
ax(3) = nexttile(layout);
plot(blend.Time,[blend.Data(:,1),sum(blend.Data(:,2:3),2)],'LineWidth',1.5);
ylabel('Wheel torque sum (N m)'); legend('Rear regeneration','Four-wheel EMB','Location','best');
ax(4) = nexttile(layout);
plot(bat.Time,[bat.Data(:,1),sum(bat.Data(:,2:3),2),bat.Data(:,4)]/1000,'LineWidth',1.35);
ylabel('DC power (kW)'); legend('Generated','EMB draw','Net battery','Location','best');
ax(5) = nexttile(layout);
plot(bat.Time,100*bat.Data(:,6),'LineWidth',1.5); ylabel('Battery SOC (%)'); xlabel('Time (s)');
ax(6) = nexttile(layout);
plot(bat.Time,bat.Data(:,7),'LineWidth',1.5); ylabel('Gross recovered energy (Wh)'); xlabel('Time (s)');
for k=1:numel(ax)
    hold(ax(k),'on'); grid(ax(k),'on');
    for j=1+(k==1):numel(events)
        xline(ax(k),events(j),':','Color',[0.40 0.45 0.5],'HandleVisibility','off');
    end
end
for j=1:numel(events)
    xline(ax(1),events(j),':',labels{j},'Color',[0.40 0.45 0.5],'HandleVisibility','off');
end
linkaxes(ax,'x');
plotEnd = v.Time(end);
if ~isempty(stopIndex)
    plotEnd = min(plotEnd,v.Time(stopIndex)+2);
end
xlim(ax(1),[0 plotEnd]);
if ~isempty(exportFile)
    exportgraphics(fig,exportFile,'Resolution',160);
end
end
