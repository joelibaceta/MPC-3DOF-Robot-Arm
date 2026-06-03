function robot = robotParams()
%ROBOTPARAMS  Parametros geometricos e inerciales del robot antropomorfico 3 GDL.
%
%   Modelo tomado de: Zhou, Zhang & Li (2022), "Model Predictive Control Design
%   of a 3-DOF Robot Arm Based on Recognition of Spatial Coordinates",
%   arXiv:2209.01706. La estructura cinematica (tabla DH) corresponde a la
%   Tabla I del paper:
%
%       Eslabon |  a_i  | alpha_i | d_i | theta_i
%       --------+-------+---------+-----+---------
%          1    |   0   |  pi/2   |  0  |  q1
%          2    |  a2   |   0     |  0  |  q2
%          3    |  a3   |   0     |  0  |  q3
%
%   NOTA: el paper no entrega las longitudes a2, a3 de forma numerica. Se asumen
%   valores plausibles para un brazo de escritorio accionado por servos DS3218 y
%   se declaran explicitamente aqui (supuesto de diseno documentado en el informe).

    robot.name = 'Antropomorfico 3R (arXiv:2209.01706)';

    % --- Longitudes de eslabon (m) ---
    robot.a2 = 0.25;   % eslabon 2 (brazo)
    robot.a3 = 0.20;   % eslabon 3 (antebrazo)

    % --- Tabla DH: [theta_offset, d, a, alpha] ---
    % theta es la variable articular; aqui se listan los offsets (todos 0).
    robot.DH = [ 0,  0,         0,      pi/2;    % eslabon 1
                 0,  0,  robot.a2,         0;    % eslabon 2
                 0,  0,  robot.a3,         0 ];  % eslabon 3

    % --- Limites articulares (rad). Recorrido tipico de servo ~270 deg ---
    robot.qmin = deg2rad([-150, -120, -150]);
    robot.qmax = deg2rad([ 150,  120,  150]);

    % --- Parametros inerciales (modelo de barra delgada uniforme) ---
    robot.g0 = 9.81;                 % gravedad (m/s^2)
    robot.m  = [0.40, 0.35, 0.20];   % masas de eslabon (kg), incluyen servos
    % El eslabon 1 gira alrededor del eje vertical (a1 = 0): no contribuye al
    % par gravitatorio, lo que es consistente con g(q) del paper (primera fila = 0).
end
