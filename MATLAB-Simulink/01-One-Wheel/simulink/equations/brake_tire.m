function y = brake_tire(u,p)
v=max(u(1),0); w=max(u(2),0); mupeak=u(3);
lambda=(v-p(1)*w)/max(v,p(2));
s=min(abs(lambda),1);
mu=max(0,p(3)*(1-exp(-p(4)*s))-p(5)*s)*mupeak/p(6);
Fx=sign(lambda)*mu*p(7)*p(8);
if v<=p(9) && p(1)*w<=0.15
    Fx=0;
end
y=[Fx;lambda;mu];
end
