function [q, qd, qdd] = trajQuintic(q0, qf, tf, t)
%TRAJQUINTIC  Interpolador polinomico quintico (5to grado) en el espacio articular.
%
%   [q, qd, qdd] = trajQuintic(q0, qf, tf, t)
%
%   Trayectoria de q0 a qf en tiempo tf con velocidad y aceleracion nulas en los
%   extremos (qd(0)=qd(tf)=0, qdd(0)=qdd(tf)=0). Perfil mas suave que el cubico.
%
%       q(t) = a0 + a1 t + a2 t^2 + a3 t^3 + a4 t^4 + a5 t^5
%       a0=q0, a1=0, a2=0,
%       a3 = 10(qf-q0)/tf^3, a4 = -15(qf-q0)/tf^4, a5 = 6(qf-q0)/tf^5

    a0 = q0;  a1 = 0;  a2 = 0;
    a3 =  10*(qf - q0)/tf^3;
    a4 = -15*(qf - q0)/tf^4;
    a5 =   6*(qf - q0)/tf^5;

    q   = a0 + a1*t + a2*t.^2 + a3*t.^3 + a4*t.^4 + a5*t.^5;
    qd  = a1 + 2*a2*t + 3*a3*t.^2 + 4*a4*t.^3 + 5*a5*t.^4;
    qdd = 2*a2 + 6*a3*t + 12*a4*t.^2 + 20*a5*t.^3;
end
