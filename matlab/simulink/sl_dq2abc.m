function xabc = sl_dq2abc(xdq, th)
%SL_DQ2ABC Inverse Park and Clarke transforms (amplitude invariant).
%#codegen
c = cos(th); s = sin(th);
xal = c*xdq(1) - s*xdq(2); xbe = s*xdq(1) + c*xdq(2);
xabc = [xal; -0.5*xal + sqrt(3)/2*xbe; -0.5*xal - sqrt(3)/2*xbe];
end
