function y = brake_emb_controller(u,p)
% Contact inversion feedforward and force/position-to-speed, speed PI.
T=max(u(1),0); F=u(2); theta=u(3); omega=u(4); ready=u(5); z=u(6);
Ts=p(1); factor=p(2); alpha=p(3); gap=p(4); readygap=p(5);
k1=p(6); k2=p(7); Fmax=p(8); Ktheta=p(9); KF=p(10);
Kw=p(11); Kiw=p(12); Kt=p(13); Imax=p(14); wmax=p(15);
Fref=min(T/factor,Fmax);
if Fref>0
    delta=2*Fref/(k1+sqrt(k1*k1+4*k2*Fref));
    thetaRef=(gap+delta)/alpha;
elseif ready>0.5
    thetaRef=(gap-readygap)/alpha;
else
    thetaRef=0;
end
wref=min(max(Ktheta*(thetaRef-theta)+KF*(Fref-F),-wmax),wmax);
ew=wref-omega;
% Ideal transmission load feedforward. Friction is compensated only in motion.
ff=(alpha*F+p(16)*omega+p(17)*tanh(wref/p(18)))/Kt;
unsat=Kw*ew+Kiw*z+ff;
iq=min(max(unsat,-Imax),Imax);
znext=z+Ts*(ew+(iq-unsat)/max(Kw,1e-6));
y=[iq;znext;Fref;thetaRef];
end
