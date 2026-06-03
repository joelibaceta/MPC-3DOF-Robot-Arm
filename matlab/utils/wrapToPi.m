function a = wrapToPi(a)
%WRAPTOPI  Envuelve un angulo (rad) al intervalo (-pi, pi].
%   Implementacion propia para no depender del Mapping Toolbox.
    a = mod(a + pi, 2*pi) - pi;
    a(a == -pi) = pi;
end
