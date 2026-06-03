%% runAll - Ejecuta todas las secciones de la simulacion y genera las figuras
% Brazo antropomorfico 3 GDL (modelo arXiv:2209.01706).
% Compatible con MATLAB y GNU Octave.
%
% NOTA: cada script de seccion ejecuta 'clear' al inicio (para ser autonomo),
% por lo que aqui se invocan de forma secuencial explicita (sin variables de
% bucle que 'clear' pudiera borrar).

here = fileparts(mfilename('fullpath'));
if ~isempty(here), cd(here); end
addpath(fullfile(here,'utils'));        % helpers basicos (DH, plotArm, equalCube, ...)

disp('========== S1: Cinematica directa =========='); run('s1_forward_kinematics.m');  close all;
disp('========== S2: Cinematica inversa =========='); run('s2_inverse_kinematics.m');   close all;
disp('========== S3: Jacobiano y singularidades =='); run('s3_jacobian_singularities.m'); close all;
disp('========== S4: Control cinematico =========='); run('s4_kinematic_control.m');     close all;
disp('========== S5: Dinamica ===================='); run('s5_dynamics.m');              close all;

disp('Todas las secciones ejecutadas. Figuras en ../informe/figs/');
