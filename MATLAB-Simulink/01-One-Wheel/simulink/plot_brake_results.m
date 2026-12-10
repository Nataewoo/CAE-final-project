function plot_brake_results(logs,cases,outdir)
f=figure('Visible','off','Color','w','Position',[50 50 1200 850]);
for panel=1:4
    subplot(2,2,panel); hold on; grid on;
    for k=1:2
        s=logs{k};
        if panel==1, y=-s.accel; label='Deceleration (m/s^2)'; end
        if panel==2, y=s.jerk; y(s.v<=0.2)=NaN; label='Jerk for v > 0.2 m/s (m/s^3)'; end
        if panel==3, y=s.Tregen+s.Temb; label='Total wheel brake torque (Nm)'; end
        if panel==4, y=s.Enet_J/3600; label='Net battery energy (Wh)'; end
        plot(s.time,y,'LineWidth',1.2,'DisplayName',cases(k).name);
    end
    xlabel('Time (s)'); ylabel(label); legend('Location','best','Interpreter','none');
    xlim([0 13]);
end
exportgraphics(f,fullfile(outdir,'accelerator_release.png'),'Resolution',150); close(f);
f=figure('Visible','off','Color','w','Position',[50 50 1200 850]);
for panel=1:4
    subplot(2,2,panel); hold on; grid on;
    for k=7:10
        s=logs{k};
        if panel==1, y=s.lambda; label='Wheel slip'; end
        if panel==2, y=s.v*3.6; label='Vehicle speed (km/h)'; end
        if panel==3, y=s.Tregen+s.Temb; label='Total wheel brake torque (Nm)'; end
        if panel==4, y=s.Enet_J/3600; label='Net battery energy (Wh)'; end
        plot(s.time,y,'LineWidth',1.0,'DisplayName',cases(k).name);
    end
    xlabel('Time (s)'); ylabel(label); legend('Location','best','Interpreter','none');
    xlim([0 13]);
end
exportgraphics(f,fullfile(outdir,'low_mu_ABCD.png'),'Resolution',150); close(f);
f=figure('Visible','off','Color','w','Position',[50 50 1200 850]);
for panel=1:4
    subplot(2,2,panel); hold on; grid on;
    for k=3:6
        s=logs{k};
        if panel==1, y=s.Tregen; label='Actual regeneration (Nm)'; end
        if panel==2, y=s.Temb; label='Actual EMB torque (Nm)'; end
        if panel==3, y=s.Tregen+s.Temb-s.B; label='Total torque error (Nm)'; end
        if panel==4, y=s.jerk; y(s.v<=0.2)=NaN; label='Jerk for v > 0.2 m/s (m/s^3)'; end
        plot(s.time,y,'LineWidth',1.0,'DisplayName',cases(k).name);
    end
    xlabel('Time (s)'); ylabel(label); legend('Location','best','Interpreter','none');
    xlim([1.7 2.7]);
end
exportgraphics(f,fullfile(outdir,'regen_loss_ABCD.png'),'Resolution',150); close(f);
end
