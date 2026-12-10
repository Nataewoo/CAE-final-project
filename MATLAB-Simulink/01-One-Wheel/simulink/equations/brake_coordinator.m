function y = brake_coordinator(u,p)
% Actual torque feedback is sampled one controller tick earlier.
% Low-speed preview uses current speed/deceleration; no future BMS signal.
B=u(1); Tmax=u(2); TR=u(3); TE=u(4); v=u(5); d=u(6);
active=u(7); release=u(8); raw=u(9); oldR=u(10); oldE=u(11);
improved=p(1); Emax=p(2); tpreview=p(3); vlo=p(4); vhi=p(5);
Rnom=min(B,Tmax);
E=max(0,B-Rnom); R=Rnom;
if improved>0 && active<0.5
    qnow=min(max((v-vlo)/(vhi-vlo),0),1);
    qnext=min(max((v-tpreview*d-vlo)/(vhi-vlo),0),1);
    predicted=Tmax;
    if qnow>1e-6
        predicted=Tmax*qnext/qnow;
    end
    E=min(max(B-min(B,predicted),0),Emax);
    R=min(Tmax,max(B-TE,0));
end
% Both channels share this supervisor during an ABS torque release.
if active>0.5 && (release>0.5 || TR+TE>B+5)
    R=min([R,oldR,max(B-TE,0)]);
    E=min([E,oldE,max(B-TR,0)]);
end
E=min(max(E,0),Emax);
R=min(max(R,0),Tmax);
ready=double(raw>0 && (improved>0 || active>0.5));
if v<=p(6) && raw>0
    R=0; E=p(7); ready=1;    % Clamp force maintained at standstill
end
y=[R;E;ready];
end
