function y = breakWrap(y, thr)
%BREAKWRAP  Inserta NaN donde una curva angular salta (envoltura -pi/pi).
%   y = breakWrap(y)        umbral por defecto 90 grados (pi/2 rad)
%   y = breakWrap(y, thr)   umbral en radianes
%
%   Evita que plot() trace segmentos verticales espurios al cruzar +-pi.
    if nargin < 2, thr = pi/2; end
    d = [0, abs(diff(y))];
    y(d > thr) = NaN;
end
