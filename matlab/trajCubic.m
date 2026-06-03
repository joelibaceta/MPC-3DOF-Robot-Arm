function [q, qd, qdd] = trajCubic(q0, qf, tf, t)
%TRAJCUBIC  Interpolador polinomico cubico (3er grado) en el espacio articular.
%
%   [q, qd, qdd] = trajCubic(q0, qf, tf, t)
%
%   Genera una trayectoria de q0 a qf en tiempo tf con velocidades nulas en los
%   extremos (qd(0)=qd(tf)=0). q0, qf escalares; t vector de tiempos.
%
%       q(t)   = a0 + a1 t + a2 t^2 + a3 t^3
%       a0 = q0,  a1 = 0,
%       a2 = 3(qf-q0)/tf^2,  a3 = -2(qf-q0)/tf^3

    a0 = q0;
    a1 = 0;
    a2 = 3*(qf - q0)/tf^2;
    a3 = -2*(qf - q0)/tf^3;

    q   = a0 + a1*t + a2*t.^2 + a3*t.^3;
    qd  = a1 + 2*a2*t + 3*a3*t.^2;
    qdd = 2*a2 + 6*a3*t;
end
