function [M, C, g] = armDynamics(robot, q, qd)
%ARMDYNAMICS  Modelo dinamico del brazo 3R:  M(q) qdd + C(q,qd) qd + g(q) = tau.
%
%   [M, C, g] = armDynamics(robot, q, qd)
%
%   Implementacion NUMERICA (sin Symbolic Toolbox, compatible con Octave):
%     - M(q) y g(q) mediante los Jacobianos de los centros de masa (metodo del
%       Jacobiano / cuerpo rigido compuesto).
%     - C(q,qd) mediante simbolos de Christoffel obtenidos por diferencias
%       finitas de M(q).
%
%   Modelo fisico: eslabones 2 y 3 como barras delgadas uniformes (brazo y
%   antebrazo); el eslabon 1 (eje vertical, a1=0) aporta una inercia de rotor
%   Izz1 alrededor del eje de la base.

    q  = q(:);  qd = qd(:);
    M = massMatrix(robot, q);

    % g(q): a partir de la energia potencial,  g_k = sum_i m_i g0 * Jv_i(3,:)
    g = gravityVector(robot, q);

    % C(q,qd) por simbolos de Christoffel:  C_kj = sum_i c_{ijk} qd_i
    %   c_{ijk} = 1/2 ( dM_kj/dq_i + dM_ki/dq_j - dM_ij/dq_k )
    n = 3;  C = zeros(n);
    dM = massMatrixGradient(robot, q);      % dM(:,:,i) = dM/dq_i
    for k = 1:n
        for j = 1:n
            cval = 0;
            for i = 1:n
                cijk = 0.5*( dM(k,j,i) + dM(k,i,j) - dM(i,j,k) );
                cval = cval + cijk*qd(i);
            end
            C(k,j) = cval;
        end
    end
end

% ----------------------------------------------------------------------------
function M = massMatrix(robot, q)
    n = 3;  M = zeros(n);
    [Jv, Jw, Rc, Ic, m] = comJacobians(robot, q);
    for i = 1:n
        M = M + m(i)*(Jv{i}'*Jv{i}) + Jw{i}'*(Rc{i}*Ic{i}*Rc{i}')*Jw{i};
    end
    M = 0.5*(M + M');     % fuerza simetria numerica
end

function g = gravityVector(robot, q)
    n = 3;  g = zeros(n,1);
    [Jv, ~, ~, ~, m] = comJacobians(robot, q);
    for i = 1:n
        g = g + m(i)*robot.g0*Jv{i}(3,:)';
    end
end

function dM = massMatrixGradient(robot, q)
    n = 3;  dM = zeros(n,n,n);  h = 1e-6;
    for i = 1:n
        dq = zeros(n,1); dq(i) = h;
        Mp = massMatrix(robot, q+dq);
        Mm = massMatrix(robot, q-dq);
        dM(:,:,i) = (Mp - Mm)/(2*h);
    end
end

% ----------------------------------------------------------------------------
function [Jv, Jw, Rc, Ic, m] = comJacobians(robot, q)
%COMJACOBIANS  Jacobianos (3x3), rotaciones e inercias de cada centro de masa.
    [~, Ts, ~] = fkine(robot, q);
    p = zeros(3,4);
    for f = 1:4, p(:,f) = Ts(1:3,4,f); end     % origenes: base, fr1, fr2, EF

    a2 = robot.a2;  a3 = robot.a3;  m = robot.m;

    % Centros de masa:
    %  link1: en el origen (eje vertical)
    %  link2: punto medio entre fr1 y fr2
    %  link3: punto medio entre fr2 y EF
    pc = { p(:,1), (p(:,2)+p(:,3))/2, (p(:,3)+p(:,4))/2 };
    upto = [1, 2, 3];                            % articulaciones que afectan a cada COM

    % Ejes z y origenes de cada articulacion
    z = cell(1,3); o = cell(1,3);
    for jj = 1:3
        z{jj} = Ts(1:3,3,jj);  o{jj} = Ts(1:3,4,jj);
    end

    Jv = cell(1,3);  Jw = cell(1,3);
    for i = 1:3
        Jvi = zeros(3,3);  Jwi = zeros(3,3);
        for jj = 1:upto(i)
            Jvi(:,jj) = cross(z{jj}, pc{i} - o{jj});
            Jwi(:,jj) = z{jj};
        end
        Jv{i} = Jvi;  Jw{i} = Jwi;
    end

    % Rotaciones de los sistemas de cada eslabon (para girar la inercia)
    Rc = { Ts(1:3,1:3,2), Ts(1:3,1:3,3), Ts(1:3,1:3,4) };

    % Inercias en ejes locales (barra delgada a lo largo de x local):
    %   Ixx ~ 0,  Iyy = Izz = (1/12) m L^2
    Ic = cell(1,3);
    Ic{1} = diag([0, 0, 0.5*m(1)*0.03^2]);          % rotor de la base (Izz)
    Ic{2} = diag([1e-4, (1/12)*m(2)*a2^2, (1/12)*m(2)*a2^2]);
    Ic{3} = diag([1e-4, (1/12)*m(3)*a3^2, (1/12)*m(3)*a3^2]);
end
