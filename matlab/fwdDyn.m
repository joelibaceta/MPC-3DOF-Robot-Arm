function qdd = fwdDyn(robot, q, qd, tau)
%FWDDYN  Dinamica directa: aceleracion articular dada la postura, velocidad y par.
%   qdd = M(q)^-1 ( tau - C(q,qd) qd - g(q) )
    [M, C, g] = armDynamics(robot, q(:), qd(:));
    qdd = M \ (tau(:) - C*qd(:) - g);
end
