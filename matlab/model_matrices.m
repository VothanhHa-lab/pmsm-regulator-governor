function [A, B, Bi] = model_matrices(P, we, Ts)
%MODEL_MATRICES ZOH model (6): i(k+1) = A i(k) + B [v(k) + w].
we = 5*round(we/5);   % same speed quantisation as the Python cache
F = [-P.Rs/P.Ld, we*P.Lq/P.Ld; -we*P.Ld/P.Lq, -P.Rs/P.Lq];
G = diag([1/P.Ld, 1/P.Lq]);
A = expm(F*Ts); B = F\(A - eye(2))*G; Bi = inv(B);
end
