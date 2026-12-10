function y = brake_vehicle_accel(u,p)
Fx=u(1); TR=u(2); TE=u(3); v=u(4); w=u(5); raw=u(6);
av=-Fx/p(1);
aw=(p(2)*Fx-TR-TE)/p(3);
if v<=p(4) && raw>0
    av=0;
    aw=min(aw,0);
end
if v<=0 && av<0
    av=0;
end
if w<=0 && aw<0
    aw=0;
end
y=[av;aw];
end
