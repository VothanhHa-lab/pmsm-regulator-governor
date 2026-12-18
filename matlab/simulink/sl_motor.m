function [didq, Te] = sl_motor(vdq, idq, we, pl)
%SL_MOTOR IPMSM in the rotor frame, (2)-(4), no saturation: current derivatives and torque.
%   pl = [Rs Ld Lq psi p]
%#codegen
Rs = pl(1); Ld = pl(2); Lq = pl(3); psi = pl(4); p = pl(5);
did = (vdq(1) - Rs*idq(1) + we*Lq*idq(2))/Ld;
diq = (vdq(2) - Rs*idq(2) - we*Ld*idq(1) - we*psi)/Lq;
didq = [did; diq];
Te = 1.5*p*(psi*idq(2) + (Ld - Lq)*idq(1)*idq(2));
end
