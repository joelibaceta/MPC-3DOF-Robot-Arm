%% S1 - Cinematica directa del brazo antropomorfico 3 GDL
% Modelo: Zhou, Zhang & Li (2022), arXiv:2209.01706 (Tabla I).
% Este script verifica la cinematica directa (FK) y dibuja el robot y su
% espacio de trabajo.
clc; clear; close all;
addpath(fullfile(fileparts(mfilename('fullpath')),'utils'));  % helpers basicos
figdir = fullfile('..','informe','figs');
if ~exist(figdir,'dir'), mkdir(figdir); end

robot = robotParams();

%% 1) FK de una configuracion de ejemplo
q = deg2rad([30, 45, -60]);          % [q1 q2 q3]
[T, Ts, p] = fkine(robot, q);

fprintf('Pose del efector final (q = [30 45 -60] deg):\n');
disp(T);
fprintf('Posicion p = [%.4f  %.4f  %.4f] m\n\n', p);

% Verificacion analitica con las ecuaciones del paper (7a-7c)
a2 = robot.a2; a3 = robot.a3;
c1=cos(q(1)); s1=sin(q(1)); c2=cos(q(2)); s2=sin(q(2));
c23=cos(q(2)+q(3)); s23=sin(q(2)+q(3));
p_analitico = [ c1*(a2*c2 + a3*c23);
                s1*(a2*c2 + a3*c23);
                     a2*s2 + a3*s23 ];
fprintf('Error FK numerica vs analitica: %.2e m\n', norm(p - p_analitico));

%% 2) Dibujo del robot en la configuracion de ejemplo
fig = figure('Color','w','Position',[100 100 560 460]);
plotArm(robot, q, [], true);
[~,Ts,~] = fkine(robot, q);  Pjoints = squeeze(Ts(1:3,4,:));
equalCube([Pjoints, [0;0;0]]);          % aspecto cubico real (incluye la base)
title('Cinematica directa: configuracion q = [30, 45, -60]\circ');
view(135,20);
saveFig(fig, fullfile(figdir,'s1_pose.png'));

%% 3) Nube del espacio de trabajo (muestreo aleatorio del espacio articular)
N = 6000;
Q = robot.qmin + (robot.qmax - robot.qmin).*rand(N,3);
P = zeros(N,3);
for k = 1:N
    [~,~,P(k,:)] = fkine(robot, Q(k,:));
end

fig = figure('Color','w','Position',[100 100 560 460]);
scatter3(P(:,1), P(:,2), P(:,3), 4, P(:,3), 'filled'); hold on;
plotArm(robot, q, [0.1 0.1 0.1]);
axis equal; grid on; colormap(jet); colorbar;
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
title('Espacio de trabajo alcanzable (muestreo de Monte Carlo)');
view(135,20);
saveFig(fig, fullfile(figdir,'s1_workspace.png'));

disp('S1 completado: figuras s1_pose.png y s1_workspace.png generadas.');
