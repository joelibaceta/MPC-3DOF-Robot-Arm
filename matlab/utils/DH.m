function T = DH(theta, d, a, alpha)
%DH  Matriz de transformacion homogenea de un eslabon (convencion DH estandar/distal).
%
%   T = DH(theta, d, a, alpha) devuelve la matriz 4x4
%
%       A_i = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
%
%   que relaciona el sistema {i} con el sistema {i-1}.
%
%   Entradas:
%       theta  - angulo de la articulacion (rad)
%       d      - desplazamiento a lo largo de z_{i-1} (m)
%       a      - longitud del eslabon a lo largo de x_i (m)
%       alpha  - torsion del eslabon alrededor de x_i (rad)
%
%   Esta es la convencion empleada en los ejemplos de clase (funcion DHL) y
%   equivalente a la matriz de transformacion (3) del paper de referencia.

    ct = cos(theta);  st = sin(theta);
    ca = cos(alpha);  sa = sin(alpha);

    T = [ ct, -st*ca,  st*sa, a*ct;
          st,  ct*ca, -ct*sa, a*st;
           0,     sa,     ca,    d;
           0,      0,      0,    1 ];
end
