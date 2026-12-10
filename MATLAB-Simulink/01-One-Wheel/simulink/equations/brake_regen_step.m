function y = brake_regen_step(u,p)
command=u(1); cap=u(2); state=u(3);
command=min(max(command,0),cap);
next=min(max(state+(1-exp(-p(1)/p(2)))*(command-state),0),cap);
actual=min(max(state,0),cap);
y=[actual;next];
end
