function [r, alpha] = sl_governor(i, istar, r_prev, i_prev, e_prev, v_prev, wm, Vdc, A, Bi, gp, sched_rpm, sched_logS)
%SL_GOVERNOR Reference shaping, one update (Algorithm 1). gp = [mode kz N vg Ig tV tI slew Ts],
%   Vg = vg Vdc/sqrt(3) from the measured DC voltage; A, Bi from the regulator model block (6).
%   mode 0: none (DCVR), 1: one-step governor (Prop. 1), 2: N-step governor (14),
%   3: tightened N-step governor, 4: fixed ramp (slew A/s), 5: speed-scheduled ramp.
%   Predictions use Lemma 1, (13), for the ONE-update computation delay (Assumption 1);
%   one-step: Proposition 1 with (10)-(11); N-step: constraints (15) over j < N (N = N*, (16)).
%#codegen
mode = gp(1); kz = gp(2); N = gp(3); Vg = gp(4)*Vdc/sqrt(3); Ig = gp(5); tV = gp(6); tI = gp(7);
slew = gp(8); Ts = gp(9);
g = istar - r_prev; alpha = 1;
if mode == 1
    v0 = v_prev + kz*Bi*(r_prev - i - A*e_prev);
    alpha = sl_alpha(v0, kz*Bi*g, Vg);
elseif mode == 2 || mode == 3
    if mode == 2, tV = 0; tI = 0; end
    [V0, I0] = predict(r_prev, i, r_prev, i_prev, e_prev, v_prev, A, Bi, kz, N);
    [V1, I1] = predict(istar, i, r_prev, i_prev, e_prev, v_prev, A, Bi, kz, N);
    for j = 1:N
        lim = Vg - tV*(j > 1);
        alpha = min(alpha, sl_alpha(V0(:, j), V1(:, j) - V0(:, j), lim));
    end
    for j = 1:N
        alpha = min(alpha, sl_alpha(I0(:, j), I1(:, j) - I0(:, j), Ig - tI));
    end
elseif mode == 4 || mode == 5
    S = slew;
    if mode == 5
        n = min(max(abs(wm)*60/(2*pi), sched_rpm(1)), sched_rpm(end));
        S = exp(interp1(sched_rpm, sched_logS, n));
    end
    mag = norm(g);
    if mag > S*Ts, alpha = S*Ts/mag; end
end
r = r_prev + alpha*g;
end

function [V, I] = predict(r, i, r1, i1, e1, vprev, A, Bi, kz, N)
% v_hat_j (j = 0..N-1) and i_hat_j (j = 2..N+1) for a reference held at r (Lemma 1, (12)).
V = zeros(2, 40); I = zeros(2, 40);
e = r - i; v = vprev + kz*Bi*(e - A*e1); V(:, 1) = v;
ip = i; ic = i + kz*(r1 - i1); ep = e;
for j = 1:N
    if j <= N - 1
        ej = r - ic; v = v + kz*Bi*(ej - A*ep); V(:, j + 1) = v; ep = ej;
    end
    nxt = ic + kz*(r - ip); I(:, j) = nxt; ip = ic; ic = nxt;
end
end

function al = sl_alpha(v0, g, lim)
% Proposition 1: largest alpha in [0, 1] with |v0 + alpha g| <= lim.
a2 = g.'*g; a1 = v0.'*g; a0 = v0.'*v0 - lim^2;
if a0 + 2*a1 + a2 <= 0
    al = 1;
elseif a0 >= 0
    al = 0;
elseif a2 <= 1e-300
    al = 1;
else
    al = min(1, max(0, (-a1 + sqrt(max(a1^2 - a2*a0, 0)))/a2));
end
end
