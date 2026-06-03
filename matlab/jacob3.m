function [J, Jp, detJp, w] = jacob3(robot, q)
%JACOB3  Jacobiano geometrico del brazo antropomorfico 3R.
%
%   [J, Jp, detJp, w] = jacob3(robot, q)
%
%   Salidas:
%       J     - Jacobiano geometrico 6x3  [Jv; Jw]  (lineal; angular)
%       Jp    - parte de posicion 3x3 (Jv)
%       detJp - determinante de Jp
%       w     - medida de manipulabilidad de Yoshikawa, w = sqrt(det(Jp*Jp'))
%
%   Para articulaciones de revoluta:
%       Jv_i = z_{i-1} x (p_e - p_{i-1})
%       Jw_i = z_{i-1}
%
%   Resultado analitico del determinante (ver informe):
%       det(Jp) = -a2 a3 s3 (a2 c2 + a3 c23)
%   que se anula en las singularidades de codo (s3 = 0) y de hombro
%   (a2 c2 + a3 c23 = 0).

    [~, Ts, pe] = fkine(robot, q);

    J = zeros(6,3);
    for i = 1:3
        Tprev = Ts(:,:,i);        % sistema {i-1}
        z = Tprev(1:3,3);
        p = Tprev(1:3,4);
        J(1:3,i) = cross(z, pe - p);
        J(4:6,i) = z;
    end

    Jp    = J(1:3,:);
    detJp = det(Jp);
    w     = sqrt(max(det(Jp*Jp'), 0));
end
