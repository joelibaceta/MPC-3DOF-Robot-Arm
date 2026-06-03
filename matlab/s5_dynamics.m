%% S5 - Dinamica del brazo antropomorfico 3 GDL
% Modelo: M(q) qdd + C(q,qd) qd + g(q) = tau   (formulacion de Euler-Lagrange).
% Parte A: par gravitatorio g(q) en funcion de la postura (eco del paper:
%          los pares tienden a una constante que sostiene la gravedad).
% Parte B: dinamica directa con control par-calculado (computed torque / PD +
%          compensacion de gravedad) que lleva el robot a una postura deseada,
%          integrada con un RK4 propio (sin dependencias).
clc; clear; close all;
addpath(fullfile(fileparts(mfilename('fullpath')),'utils'));  % helpers basicos
figdir = fullfile('..','informe','figs');
if ~exist(figdir,'dir'), mkdir(figdir); end

robot = robotParams();

%% Verificacion: matriz de inercia simetrica y definida positiva
q0 = deg2rad([20 40 -50]);
[M,C,g] = armDynamics(robot, q0, [0 0 0]);
Mt = M';
fprintf('M simetrica? max|M-M^T| = %.2e\n', max(abs(M(:)-Mt(:))));
fprintf('Autovalores de M (deben ser > 0): %s\n', mat2str(eig(M)',3));
fprintf('g(q0) = [%.4f %.4f %.4f] N*m\n\n', g);

%% ===================== PARTE A: par gravitatorio ========================
q2v = linspace(-pi/2, pi/2, 80);
G = zeros(numel(q2v),3);
for k = 1:numel(q2v)
    [~,~,gk] = armDynamics(robot, [0, q2v(k), deg2rad(30)], [0 0 0]);
    G(k,:) = gk';
end
fig = figure('Color','w','Position',[100 100 600 420]);
plot(rad2deg(q2v), G(:,1),'LineWidth',1.5); hold on;
plot(rad2deg(q2v), G(:,2),'LineWidth',1.5);
plot(rad2deg(q2v), G(:,3),'LineWidth',1.5);
grid on; xlabel('q_2 (deg)'); ylabel('par gravitatorio (N\cdotm)');
legend('\tau_{g,1}','\tau_{g,2}','\tau_{g,3}','Location','best');
title('Par gravitatorio g(q) vs postura (q_1=0, q_3=30\circ)');
saveFig(fig, fullfile(figdir,'s5_gravity_torque.png'));

%% ============= PARTE B: control par-calculado (PD + gravedad) ===========
qd_des = deg2rad([40 50 -60])';      % postura deseada (constante)
q   = deg2rad([0 0 0])';             % postura inicial
qdd = [0 0 0]'; qv = [0 0 0]';
dt = 0.002;  Tend = 3;  N = round(Tend/dt);
Kp = diag([60 60 60]);  Kv = diag([16 16 16]);

Q = zeros(N,3); TAU = zeros(N,3); tvec = (1:N)*dt;
for k = 1:N
    [M,C,g] = armDynamics(robot, q, qv);
    e  = qd_des - q;  edot = -qv;
    % Ley de control par-calculado:  tau = M(Kp e + Kv edot) + C qd + g
    tau = M*(Kp*e + Kv*edot) + C*qv + g;
    % Dinamica directa con RK4 (par tau mantenido constante en el paso, ZOH).
    % Estado z = [q; qd];  dz = [qd; fwdDyn(q,qd,tau)]
    k1q = qv;                          k1v = fwdDyn(robot, q, qv, tau);
    k2q = qv + 0.5*dt*k1v;             k2v = fwdDyn(robot, q+0.5*dt*k1q, qv+0.5*dt*k1v, tau);
    k3q = qv + 0.5*dt*k2v;             k3v = fwdDyn(robot, q+0.5*dt*k2q, qv+0.5*dt*k2v, tau);
    k4q = qv + dt*k3v;                 k4v = fwdDyn(robot, q+dt*k3q,     qv+dt*k3v,     tau);
    q  = q  + (dt/6)*(k1q+2*k2q+2*k3q+k4q);
    qv = qv + (dt/6)*(k1v+2*k2v+2*k3v+k4v);
    Q(k,:) = q';  TAU(k,:) = tau';
end

fig = figure('Color','w','Position',[80 80 900 380]);
subplot(1,2,1);
plot(tvec, rad2deg(Q),'LineWidth',1.5); hold on;
plot(tvec, rad2deg(repmat(qd_des',N,1)),'k--');
grid on; xlabel('t (s)'); ylabel('q (deg)');
title('Respuesta articular (control par-calculado)');
legend('q_1','q_2','q_3','Location','best');
subplot(1,2,2);
plot(tvec, TAU,'LineWidth',1.5); grid on;
xlabel('t (s)'); ylabel('\tau (N\cdotm)');
title('Pares de control'); legend('\tau_1','\tau_2','\tau_3','Location','best');
saveFig(fig, fullfile(figdir,'s5_computed_torque.png'));

fprintf('Error final de postura: [%.3f %.3f %.3f] deg\n', rad2deg(qd_des - q));
disp('S5 completado: figuras s5_gravity_torque.png y s5_computed_torque.png generadas.');
