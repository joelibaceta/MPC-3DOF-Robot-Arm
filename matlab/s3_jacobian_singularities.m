%% S3 - Cinematica diferencial (Jacobiano) y singularidades
% Calcula el Jacobiano geometrico, verifica el determinante analitico y
% localiza las singularidades de codo y de hombro del brazo antropomorfico.
clc; clear; close all;
addpath(fullfile(fileparts(mfilename('fullpath')),'utils'));  % helpers basicos
figdir = fullfile('..','informe','figs');
if ~exist(figdir,'dir'), mkdir(figdir); end

robot = robotParams();
a2 = robot.a2;  a3 = robot.a3;

%% 1) Jacobiano en una configuracion regular
q = deg2rad([30, 45, -60]);
[J, Jp, detJp, w] = jacob3(robot, q);
fprintf('Jacobiano geometrico J (6x3) en q=[30 45 -60] deg:\n'); disp(J);
fprintf('det(Jp) numerico   = %.6f\n', detJp);

% Verificacion con la formula analitica  det(Jp) = -a2 a3 s3 (a2 c2 + a3 c23)
c2=cos(q(2)); c23=cos(q(2)+q(3)); s3=sin(q(3));
detJp_an = -a2*a3*s3*(a2*c2 + a3*c23);
fprintf('det(Jp) analitico  = %.6f\n', detJp_an);
fprintf('Error              = %.2e\n', abs(detJp - detJp_an));
fprintf('Manipulabilidad w  = %.6f\n\n', w);

%% 2) Mapa de manipulabilidad en el plano (q2,q3) con q1 fijo
n = 120;
q2v = linspace(-pi, pi, n);
q3v = linspace(-pi, pi, n);
W = zeros(n,n);
for i = 1:n
    for j = 1:n
        [~,~,~,W(i,j)] = jacob3(robot, [0, q2v(j), q3v(i)]);
    end
end

fig = figure('Color','w','Position',[100 100 600 480]);
imagesc(rad2deg(q2v), rad2deg(q3v), W); axis xy; hold on; colorbar;
% Curva de singularidad de CODO: s3=0  ->  q3 = 0, +/-180 deg
plot(rad2deg(q2v), zeros(size(q2v)), 'w--', 'LineWidth', 2);
plot(rad2deg(q2v),  180*ones(size(q2v)), 'w--', 'LineWidth', 2);
plot(rad2deg(q2v), -180*ones(size(q2v)), 'w--', 'LineWidth', 2);
% Curva de singularidad de HOMBRO: a2 c2 + a3 c23 = 0  ->  cos(q2+q3) = -a2 c2/a3
arg = -(a2*cos(q2v))/a3;                 % solo existe si |arg| <= 1 (aqui a2>a3)
base = acos(arg);  base(abs(arg) > 1) = NaN;     % donde no hay singularidad -> NaN
q3s_p = breakWrap(wrapToPi( base - q2v));
q3s_n = breakWrap(wrapToPi(-base - q2v));
plot(rad2deg(q2v), rad2deg(q3s_p), 'r-', 'LineWidth', 2);
plot(rad2deg(q2v), rad2deg(q3s_n), 'r-', 'LineWidth', 2);
xlabel('q_2 (deg)'); ylabel('q_3 (deg)');
title('Manipulabilidad w(q_2,q_3).  Blanco: sing. codo.  Rojo: sing. hombro');
saveFig(fig, fullfile(figdir,'s3_manipulability.png'));

%% 3) Configuraciones singulares concretas
% Codo extendido (q3 = 0): el brazo pierde movilidad radial
qe = deg2rad([20, 40, 0]);
[~,~,detE] = jacob3(robot, qe);
% Hombro: efector sobre el eje z0 (a2 c2 + a3 c23 = 0)
q2h = deg2rad(60);
q3h = acos(-(a2*cos(q2h))/a3) - q2h;     % resuelve a2 c2 + a3 c23 = 0
qh  = [0, q2h, q3h];
[~,~,detH] = jacob3(robot, qh);

fprintf('Singularidad de CODO   q=[20 40 0] deg   -> det(Jp) = %.3e\n', detE);
fprintf('Singularidad de HOMBRO q=[0 60 %.1f] deg -> det(Jp) = %.3e\n', rad2deg(q3h), detH);

fig = figure('Color','w','Position',[100 100 900 400]);
[~,Tse,~] = fkine(robot, qe);  Pe = [squeeze(Tse(1:3,4,:)), [0;0;0]];
[~,Tsh,~] = fkine(robot, qh);  Ph = [squeeze(Tsh(1:3,4,:)), [0;0;0]];
subplot(1,2,1); plotArm(robot, qe, [], true); equalCube(Pe); view(135,20);
title(sprintf('Sing. de codo (q_3=0), det=%.1e', detE));
subplot(1,2,2); plotArm(robot, qh, [], true); equalCube(Ph); view(135,20);
title(sprintf('Sing. de hombro (EF sobre eje z_0), det=%.1e', detH));
saveFig(fig, fullfile(figdir,'s3_singular_poses.png'));

disp('S3 completado: figuras s3_manipulability.png y s3_singular_poses.png generadas.');
