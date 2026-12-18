function xab = sl_ipark(xdq, th)
%SL_IPARK Inverse Park transform dq -> alpha-beta at the electrical angle th.
%#codegen
c = cos(th); s = sin(th);
xab = [c*xdq(1) - s*xdq(2); s*xdq(1) + c*xdq(2)];
end
