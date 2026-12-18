function xab = sl_clarke(xabc)
%SL_CLARKE Clarke transform abc -> alpha-beta (amplitude invariant).
%#codegen
xab = [(2*xabc(1) - xabc(2) - xabc(3))/3; (xabc(2) - xabc(3))/sqrt(3)];
end
