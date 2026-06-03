%% S4 - Control cinematico
% Parte A: control en el espacio articular con interpoladores cubico y quintico
%          (estilo de los ejemplos de clase) entre dos configuraciones obtenidas
%          por cinematica inversa.
% Parte B: control cinematico en el espacio de tarea (resolved-rate) siguiendo
%          una recta cartesiana, usando el Jacobiano amortiguado (DLS) para
%          atravesar de forma segura zonas cercanas a singularidades.
clc; clear; close all;
addpath(fullfile(fileparts(mfilename('fullpath')),'utils'));  % helpers basicos
figdir = fullfile('..','informe','figs');
if ~exist(figdir,'dir'), mkdir(figdir); end

robot = robotParams();

%% ===================== PARTE A: interpoladores ==========================
pA = [0.22; -0.10; 0.10];
pB = [0.10;  0.20; 0.25];
solA = ikine(robot, pA);  qA = solA(1,:);     % primera solucion (hombro adelante, codo abajo)
solB = ikine(robot, pB);  qB = solB(1,:);

tf = 3; t = linspace(0, tf, 100);
qc = zeros(3,numel(t)); qdc = qc; qddc = qc;     % cubico
qq = zeros(3,numel(t)); qdq = qq; qddq = qq;     % quintico
for j = 1:3
    [qc(j,:),  qdc(j,:),  qddc(j,:) ] = trajCubic(  qA(j), qB(j), tf, t);
    [qq(j,:),  qdq(j,:),  qddq(j,:) ] = trajQuintic(qA(j), qB(j), tf, t);
end

% Perfiles articulares (posicion/velocidad/aceleracion): cubico vs quintico
fig = figure('Color','w','Position',[80 80 980 620]);
lab = {'q_1','q_2','q_3'};
for j = 1:3
    subplot(3,3,j);   plot(t,rad2deg(qc(j,:)),'b',t,rad2deg(qq(j,:)),'r--','LineWidth',1.5);
                      ylabel([lab{j} ' (deg)']); if j==1, title('Posicion'); end; grid on;
    subplot(3,3,j+3); plot(t,rad2deg(qdc(j,:)),'b',t,rad2deg(qdq(j,:)),'r--','LineWidth',1.5);
                      ylabel('vel (deg/s)'); if j==1, title('Velocidad'); end; grid on;
    subplot(3,3,j+6); plot(t,rad2deg(qddc(j,:)),'b',t,rad2deg(qddq(j,:)),'r--','LineWidth',1.5);
                      ylabel('acel (deg/s^2)'); xlabel('t (s)'); if j==1, title('Aceleracion'); end; grid on;
end
legend('cubico','quintico','Location','best');
saveFig(fig, fullfile(figdir,'s4_joint_profiles.png'));

% Trayectoria cartesiana resultante de ambos interpoladores
Pc = zeros(numel(t),3); Pq = zeros(numel(t),3);
for k = 1:numel(t)
    [~,~,Pc(k,:)] = fkine(robot, qc(:,k)');
    [~,~,Pq(k,:)] = fkine(robot, qq(:,k)');
end
fig = figure('Color','w','Position',[100 100 620 520]);
hC = plot3(Pc(:,1),Pc(:,2),Pc(:,3),'b','LineWidth',2); hold on;
hQ = plot3(Pq(:,1),Pq(:,2),Pq(:,3),'r--','LineWidth',2);
plotArm(robot, qA, [0.6 0.6 0.6]); plotArm(robot, qB, [0.2 0.2 0.2]);
plot3(pA(1),pA(2),pA(3),'ko','MarkerFaceColor','g','MarkerSize',9);
plot3(pB(1),pB(2),pB(3),'ko','MarkerFaceColor','m','MarkerSize',9);
[~,Tsa,~]=fkine(robot,qA); [~,Tsb,~]=fkine(robot,qB);
equalCube([squeeze(Tsa(1:3,4,:)), squeeze(Tsb(1:3,4,:)), [0;0;0]]);
legend([hC hQ],{'cubico','quintico'},'Location','northeast');
title('Trayectoria cartesiana del efector (control articular)');
view(135,25);
saveFig(fig, fullfile(figdir,'s4_cartesian_path.png'));

%% ============== PARTE B: resolved-rate con Jacobiano (DLS) ===============
% Sigue una recta de p0 a p1 en el espacio cartesiano:  q_{k+1} = q_k + dt*qd
% con  qd = Jp^T (Jp Jp^T + lambda^2 I)^-1 (xd_dot + K e)
% La recta APUNTA hacia el borde del espacio de trabajo (|p| -> a2+a3 = 0.45 m),
% acercandose a la singularidad de codo (q3 -> 0, det(Jp) -> 0): asi el
% amortiguamiento DLS resulta indispensable.
p0 = [0.18;  0.10;  0.12];
p1 = [0.42;  0.06;  0.06];        % |p1| = 0.435 m, muy cerca del alcance maximo
sol0 = ikine(robot, p0);  q = sol0(1,:)';
dt = 0.01;  Tend = 4;  steps = round(Tend/dt);
K = 5*eye(3);  lambda = 0.02;     % ganancia y factor de amortiguamiento

hist_p = zeros(steps,3); hist_pd = zeros(steps,3);
hist_det = zeros(steps,1); hist_e = zeros(steps,1);
for k = 1:steps
    s  = min((k-1)*dt/Tend, 1);             % parametro 0->1 (arranca en p0)
    pd  = (1-s)*p0 + s*p1;                   % referencia de posicion
    pdd = (p1 - p0)/Tend;                    % velocidad de referencia
    [~,~,p] = fkine(robot, q');
    [~, Jp, detJp] = jacob3(robot, q');
    e = pd - p;
    qd = Jp' * ((Jp*Jp' + lambda^2*eye(3)) \ (pdd + K*e));   % DLS
    q  = q + dt*qd;
    hist_p(k,:)=p';  hist_pd(k,:)=pd';  hist_det(k)=detJp;  hist_e(k)=norm(e);
end

fig = figure('Color','w','Position',[80 80 980 380]);
subplot(1,3,1);
hRef = plot3(hist_pd(:,1),hist_pd(:,2),hist_pd(:,3),'k--','LineWidth',1.5); hold on;
hReal= plot3(hist_p(:,1), hist_p(:,2), hist_p(:,3),'b','LineWidth',2);
grid on; equalCube([hist_pd', hist_p']); view(135,25);
legend([hRef hReal],{'referencia','real'},'Location','northeast');
xlabel('x'); ylabel('y'); zlabel('z'); title('Seguimiento de recta (DLS)');
subplot(1,3,2);
plot((1:steps)*dt, hist_e*1000,'LineWidth',1.5); grid on;
xlabel('t (s)'); ylabel('error (mm)'); title('Error de seguimiento');
subplot(1,3,3);
plot((1:steps)*dt, hist_det,'LineWidth',1.5); grid on;
xlabel('t (s)'); ylabel('det(J_p)'); title('Determinante del Jacobiano');
saveFig(fig, fullfile(figdir,'s4_resolved_rate.png'));

fprintf('Error final de seguimiento: %.3f mm\n', hist_e(end)*1000);
disp('S4 completado: figuras s4_joint_profiles, s4_cartesian_path, s4_resolved_rate generadas.');
