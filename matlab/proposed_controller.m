function [al, held] = proposed_controller(st, P, A, Bi, i, istar, Vdc, mode)
%PROPOSED_CONTROLLER Closed-form reference governor (Proposition 1, (12), (14)).
%   mode 'rg1': one-step, voltage only. 'rgN': N-step with voltage and current limits.
%   'tight': rgN with constant back-off tV (j>=1) and tI.
r = st.r; g = istar - r; Vb = Vdc/sqrt(3); Vg = P.vg*Vb; Ig = P.ig*P.Imax;
kz = P.kz;
if strcmp(mode, 'rg1')
    v0 = st.vprev + kz*Bi*(r - i - A*st.e1);
    [al, held] = largest_alpha(v0, kz*Bi*g, Vg); return
end
tV = 0; tI = 0; if strcmp(mode, 'tight'), tV = P.tV; tI = P.tI; end
[V0, I0] = predict(st, P, A, Bi, i, r);
[V1, I1] = predict(st, P, A, Bi, i, istar);
al = 1; held = false;
for j = 1:size(V0, 2)
    lim = Vg - tV*(j > 1);
    [a, h] = largest_alpha(V0(:,j), V1(:,j) - V0(:,j), lim); al = min(al, a); held = held || h;
end
for j = 1:size(I0, 2)
    [a, h] = largest_alpha(I0(:,j), I1(:,j) - I0(:,j), Ig - tI); al = min(al, a); held = held || h;
end
end

function [V, I] = predict(st, P, A, Bi, i, r)
% Predicted commands v_hat_j, j=0..N-1, and currents i_hat_j, j=2..N+1 (Lemma 1).
kz = P.kz; N = P.N;
V = zeros(2, N); I = zeros(2, N);
e = r - i; v = st.vprev + kz*Bi*(e - A*st.e1); V(:,1) = v;
ip = i; ic = i + kz*(st.r1 - st.i1); ep = e;
for j = 1:N
    if j <= N-1
        ej = r - ic; v = v + kz*Bi*(ej - A*ep); V(:,j+1) = v; ep = ej;
    end
    nxt = ic + kz*(r - ip); I(:,j) = nxt; ip = ic; ic = nxt;
end
end
