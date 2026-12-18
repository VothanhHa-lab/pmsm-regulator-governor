function [al, held] = largest_alpha(v0, g, lim)
%LARGEST_ALPHA Proposition 1: largest alpha in [0,1] with |v0 + alpha g| <= lim.
a2 = g.'*g; a1 = v0.'*g; a0 = v0.'*v0 - lim^2; held = false;
if a0 + 2*a1 + a2 <= 0, al = 1; return, end
if a0 >= 0, al = 0; held = true; return, end
if a2 <= 1e-300, al = 1; return, end
al = min(1, max(0, (-a1 + sqrt(max(a1^2 - a2*a0, 0)))/a2));
end
