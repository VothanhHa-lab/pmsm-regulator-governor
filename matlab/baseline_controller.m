function [v, st] = baseline_controller(st, P, i, w, Vdc, idem, mode)
%BASELINE_CONTROLLER Double-update DCVR (8) with voltage loop (7) and the reference
%   shaping selected by mode: 'none' | 'rg1' | 'rgN' | 'tight' | 'hanus' | 'dprio' |
%   'ramp' (st.slew in A/s) | 'sched'. (The governors call proposed_controller.)
Ts = st.Ts; kz = P.kz; we = P.p*w; Vb = Vdc/sqrt(3);
[A, B, Bi] = model_matrices(P, we, Ts);
% voltage loop (7) and current-circle clamp
st.did = min(0, st.did + P.kv*Ts*(P.v_thr*Vb - st.vmag_u));
idr = max(-P.Imax, idem(1) + st.did);
iqm = sqrt(max(P.Imax^2 - idr^2, 0));
istar = [idr; max(-iqm, min(iqm, idem(2)))];
switch mode
    case {'rg1', 'rgN', 'tight'}
        [al, held] = proposed_controller(st, P, A, Bi, i, istar, Vdc, mode);
        st.hold = st.hold + held; st.alpha = al;
        r = st.r + al*(istar - st.r);
    case {'ramp', 'sched'}
        if strcmp(mode, 'sched')
            n = min(max(abs(w)*60/(2*pi), P.sched_rpm(1)), P.sched_rpm(end));
            S = exp(interp1(P.sched_rpm, log(P.sched_S), n));
        else
            S = st.slew;
        end
        d = istar - st.r; mag = norm(d); k = 1; if mag > S*Ts, k = S*Ts/mag; end
        st.alpha = k; r = st.r + k*d;
    otherwise
        r = istar;
end
e = r - i;
u = st.vprev + kz*Bi*(e - A*st.e1);            % (8)
st.vmag_u = norm(u); vmax = P.ovm*Vb; v = u;
if st.vmag_u > vmax
    st.scaled = st.scaled + 1;
    if strcmp(mode, 'dprio')
        v(1) = max(-vmax, min(vmax, u(1)));
        v(2) = sign(u(2))*sqrt(max(vmax^2 - v(1)^2, 0));
    else
        v = u*vmax/st.vmag_u;
    end
    if strcmp(mode, 'hanus')
        e = A*st.e1 + B*(v - st.vprev)/kz;       % realizable error [36]
    end
end
st.e1 = e; st.r1 = r; st.i1 = i; st.r = r; st.vprev = v;
end
