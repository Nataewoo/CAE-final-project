function y = brake_abs(u,p)
% ABS only modifies torque after excessive slip. Positive error adds torque.
% States are previous budget, previous error, and active latch.
lambda=u(1); v=u(2); demand=u(3); oldB=u(4); olde=u(5); active=u(6);
Ts=p(1); mode=p(2); target=p(3); Kp=p(4); Ki=p(5); vlow=p(6);
e=target-lambda;
if mode==0 || v<=vlow || demand<=0
    B=demand; active=0;
elseif active<0.5 && lambda<target
    B=demand;
else
    if active<0.5
        olde=e;
    end
    active=1;
    if mode==1
        rate=0;
        if lambda<target-0.02
            rate=p(7);
        elseif lambda>target+0.02
            rate=-p(8);
        end
        B=oldB+Ts*rate;
    else
        B=oldB+Kp*(e-olde)+Ki*Ts*e;
    end
    B=min(max(B,0),demand);
end
release=double(active>0.5 && B<oldB-0.1);
y=[B;active;release;e];
end
