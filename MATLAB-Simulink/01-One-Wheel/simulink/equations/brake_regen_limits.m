function y = brake_regen_limits(u,p)
% Wheel-side battery charging limit, allocated to one corner.
w=max(u(1),0); power=max(u(2),0); soc=u(3);
q=min(max((p(1)*w-p(2))/(p(3)-p(2)),0),1);
cap=q*min(p(4),power/(p(5)*max(w,0.1)));
if soc>=p(6)
    cap=0;
end
y=cap;
end
