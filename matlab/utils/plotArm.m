function h = plotArm(robot, q, color, showEF)
%PLOTARM  Dibuja el brazo 3R en una configuracion q (rad).
%
%   h = plotArm(robot, q)                 color por defecto
%   h = plotArm(robot, q, color)          especifica el color de la linea
%   h = plotArm(robot, q, color, showEF)  showEF=true marca el efector final
%
%   Devuelve el handle de la linea del brazo (util para construir leyendas
%   limpias con una sola entrada por brazo). Dibuja un marcador cuadrado en la
%   base (origen) para anclar visualmente el robot.

    if nargin < 3 || isempty(color), color = [0 0.45 0.74]; end
    if nargin < 4, showEF = false; end

    [~, Ts, ~] = fkine(robot, q);
    P = squeeze(Ts(1:3,4,:));        % 3x4: base, art2, art3, EF

    h = plot3(P(1,:), P(2,:), P(3,:), '-o', ...
          'LineWidth', 3, 'MarkerSize', 5, ...
          'Color', color, 'MarkerFaceColor', color);
    hold on;
    plot3(0, 0, 0, 's', 'MarkerSize', 9, ...
          'MarkerFaceColor', [0.3 0.3 0.3], 'MarkerEdgeColor', 'k');   % base
    if showEF
        plot3(P(1,end), P(2,end), P(3,end), 'p', ...
              'MarkerSize', 13, 'MarkerFaceColor', [0.85 0.33 0.10], ...
              'MarkerEdgeColor', 'k');
    end
    grid on; box on;
    xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
end
