function [T, Ts, p] = fkine(robot, q)
%FKINE  Cinematica directa del brazo antropomorfico 3R.
%
%   [T, Ts, p] = fkine(robot, q)
%
%   Entradas:
%       robot - estructura de robotParams()
%       q     - vector de articulaciones [q1 q2 q3] (rad)
%
%   Salidas:
%       T  - pose homogenea 4x4 del efector final respecto a la base
%       Ts - 4x4x4 con los sistemas acumulados: Ts(:,:,1)=base, ... ,Ts(:,:,4)=EF
%       p  - posicion 3x1 del efector final
%
%   Posicion analitica resultante (verificable con las ecs. 7a-7c del paper):
%       px = c1 (a2 c2 + a3 c23)
%       py = s1 (a2 c2 + a3 c23)
%       pz =     a2 s2 + a3 s23

    DHm = robot.DH;
    T  = eye(4);
    Ts = zeros(4,4,4);
    Ts(:,:,1) = eye(4);
    for i = 1:3
        Ai = DH(q(i) + DHm(i,1), DHm(i,2), DHm(i,3), DHm(i,4));
        T  = T * Ai;
        Ts(:,:,i+1) = T;
    end
    p = T(1:3,4);
end
