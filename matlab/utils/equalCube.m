function equalCube(P, pad)
%EQUALCUBE  Fija limites de ejes cubicos e iguales alrededor de un conjunto de puntos.
%
%   equalCube(P)        P es 3xN (columnas = puntos 3D)
%   equalCube(P, pad)   agrega un margen 'pad' (m) a cada lado (def. 0.03)
%
%   Garantiza que x, y, z compartan el mismo rango, evitando que el robot se
%   vea deformado en las vistas 3D (problema tipico de 'axis equal' en 3D).

    if nargin < 2 || isempty(pad), pad = 0.03; end
    lo = min(P, [], 2);  hi = max(P, [], 2);
    c  = (hi + lo)/2;                 % centro
    r  = max(hi - lo)/2 + pad;        % semilado del cubo
    xlim([c(1)-r, c(1)+r]);
    ylim([c(2)-r, c(2)+r]);
    zlim([c(3)-r, c(3)+r]);
    daspect([1 1 1]);                 % aspecto cubico real
end
