%% S2 - Cinematica inversa del brazo antropomorfico 3 GDL
% Resuelve las articulaciones para una posicion cartesiana objetivo y verifica
% el resultado con la cinematica directa. Muestra las multiples soluciones
% (hombro adelante/atras, codo arriba/abajo).
clc; clear; close all;
addpath(fullfile(fileparts(mfilename('fullpath')),'utils'));  % helpers basicos
figdir = fullfile('..','informe','figs');
if ~exist(figdir,'dir'), mkdir(figdir); end

robot = robotParams();

%% 1) Punto objetivo (dentro del espacio de trabajo)
p_target = [0.20; 0.10; 0.15];       % m

[sols, reachable] = ikine(robot, p_target);
fprintf('Punto objetivo: [%.3f %.3f %.3f] m  -> alcanzable: %d\n', p_target, reachable);
fprintf('Numero de soluciones IK: %d\n\n', size(sols,1));

%% 2) Verificacion: cada solucion reproduce el punto objetivo
fprintf(' #   q1(deg)  q2(deg)  q3(deg)   error_FK(m)\n');
for i = 1:size(sols,1)
    [~,~,p_i] = fkine(robot, sols(i,:));
    err = norm(p_i - p_target);
    fprintf('%2d  %7.2f  %7.2f  %7.2f    %.2e\n', i, rad2deg(sols(i,:)), err);
end

%% 3) Dibujo de las soluciones IK: una por subgrafico (mas claro que superponer)
nsol = size(sols,1);
% Limites cubicos comunes a todos los subgraficos (incluye base y objetivo)
allP = [0;0;0];
for i = 1:nsol
    [~,Ts,~] = fkine(robot, sols(i,:));
    allP = [allP, squeeze(Ts(1:3,4,:)), p_target]; %#ok<AGROW>
end
colors = lines(nsol);
etiqueta = {'codo abajo / hombro adelante','codo abajo / hombro atras', ...
            'codo arriba / hombro adelante','codo arriba / hombro atras'};

fig = figure('Color','w','Position',[80 80 820 700]);
for i = 1:nsol
    subplot(2,2,i);
    plotArm(robot, sols(i,:), colors(i,:), true); hold on;
    plot3(p_target(1),p_target(2),p_target(3),'kx','MarkerSize',12,'LineWidth',2);
    equalCube(allP); view(135,20);
    lab = '';  if i <= numel(etiqueta), lab = etiqueta{i}; end
    title({sprintf('Sol %d: q=[%.0f, %.0f, %.0f]\\circ', i, rad2deg(sols(i,:))), lab});
end
try, sgtitle('Cinematica inversa: las 4 soluciones para el mismo punto objetivo'); catch, end
saveFig(fig, fullfile(figdir,'s2_ik_solutions.png'));

%% 4) Punto fuera del espacio de trabajo (caso no alcanzable)
p_far = [0.60; 0.0; 0.0];            % |p| > a2+a3 = 0.45 m
[~, reach_far] = ikine(robot, p_far);
fprintf('\nPunto lejano [0.60 0 0] m alcanzable: %d (esperado 0)\n', reach_far);

disp('S2 completado: figura s2_ik_solutions.png generada.');
