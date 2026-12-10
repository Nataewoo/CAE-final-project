function y = brake_test_inputs(u,p)
% Scenarios use the same physical limits for every controller variant.
t=u(1); scenario=p(1);
d=0; mu=0.9; power=20000;
if t>=0.5
    if scenario==1
        d=1.8;                  % Accelerator release, then stop
    elseif scenario==2
        d=2*min((t-0.5)/0.4,1);
        if t>=2
            power=2500;         % Unannounced hard charging-power reduction
        end
    elseif scenario==3
        d=6*min((t-0.5)/0.15,1);
        mu=0.28;
    else
        d=6*min((t-0.5)/0.15,1);
        if t>=2
            mu=0.28;            % Dry-to-low-mu transition
        end
    end
end
y=[d;mu;power];
end
