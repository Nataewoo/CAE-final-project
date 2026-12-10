function y = brake_reference(u,p)
% State u(3) is explicit Unit Delay feedback, not a hidden persistent state.
raw=u(1); v=u(2); old=u(3);
Ts=p(1); smooth=p(2); tau=p(3); jmax=p(4);
vlow=p(5); dstop=p(6); mass=p(7); radius=p(8); inertia=p(9);
target=raw;
if v<vlow && raw>0
    target=min(raw,dstop);
end
if smooth>0 && raw<4
    rate=min(max((target-old)/tau,-jmax),jmax);
    d=max(0,old+Ts*rate);
else
    d=target;
end
if v<=p(10)
    d=0;
end
T=(mass*radius+inertia/radius)*d;
y=[d;T];
end
