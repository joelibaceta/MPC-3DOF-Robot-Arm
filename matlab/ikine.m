function [sols, reachable] = ikine(robot, p)
%IKINE  Cinematica inversa cerrada del brazo antropomorfico 3R.
%
%   [sols, reachable] = ikine(robot, p)
%
%   Resuelve las articulaciones [q1 q2 q3] que llevan el efector final a la
%   posicion p = [px; py; pz] (m). Devuelve hasta 4 soluciones (filas), que
%   corresponden a las combinaciones:
%       - hombro adelante / atras   (q1 y q1+pi)
%       - codo arriba / codo abajo  (q3 > 0 / q3 < 0)
%
%   reachable = true si el punto esta dentro del espacio de trabajo.
%
%   Deduccion (ver informe):
%       c3 = (px^2+py^2+pz^2 - a2^2 - a3^2) / (2 a2 a3)        (ley de cosenos)
%       q3 = atan2(+/- sqrt(1-c3^2), c3)
%       q1 = atan2(py, px)   (y la solucion q1+pi)
%       r  = px cos(q1) + py sin(q1)   (alcance en el plano vertical del brazo)
%       q2 = atan2(pz, r) - atan2(a3 s3, a2 + a3 c3)

    a2 = robot.a2;  a3 = robot.a3;
    px = p(1); py = p(2); pz = p(3);

    r2 = px^2 + py^2 + pz^2;
    c3 = (r2 - a2^2 - a3^2) / (2*a2*a3);

    reachable = (abs(c3) <= 1);
    sols = [];
    if ~reachable
        return;
    end

    s3abs = sqrt(1 - c3^2);
    q1base = atan2(py, px);

    for th3 = [atan2(s3abs, c3), atan2(-s3abs, c3)]      % codo abajo / arriba
        s3 = sin(th3);  c3v = cos(th3);
        for th1 = [q1base, wrapToPi(q1base + pi)]        % hombro adelante / atras
            r  = px*cos(th1) + py*sin(th1);              % alcance proyectado (con signo)
            th2 = atan2(pz, r) - atan2(a3*s3, a2 + a3*c3v);
            sols(end+1,:) = [wrapToPi(th1), wrapToPi(th2), wrapToPi(th3)]; %#ok<AGROW>
        end
    end

    % Elimina soluciones duplicadas (p. ej. cuando py=px=0).
    % Implementacion manual para compatibilidad MATLAB/Octave (sin uniquetol).
    keep = true(size(sols,1),1);
    for i = 1:size(sols,1)
        if ~keep(i), continue; end
        for j = i+1:size(sols,1)
            if keep(j) && norm(sols(i,:) - sols(j,:)) < 1e-9
                keep(j) = false;
            end
        end
    end
    sols = sols(keep,:);
end
