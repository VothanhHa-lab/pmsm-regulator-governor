function xdq = sl_park(xab, th)
%SL_PARK Park transform alpha-beta -> dq at the electrical angle th.
%#codegen
c = cos(th); s = sin(th);
xdq = [c*xab(1) + s*xab(2); -s*xab(1) + c*xab(2)];
end
