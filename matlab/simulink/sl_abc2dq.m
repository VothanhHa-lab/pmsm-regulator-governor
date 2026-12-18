function xdq = sl_abc2dq(xabc, th)
%SL_ABC2DQ Amplitude-invariant Clarke and Park transforms.
%#codegen
xal = (2*xabc(1) - xabc(2) - xabc(3))/3; xbe = (xabc(2) - xabc(3))/sqrt(3);
c = cos(th); s = sin(th);
xdq = [c*xal + s*xbe; -s*xal + c*xbe];
end
