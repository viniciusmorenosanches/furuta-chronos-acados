function x = furuta_step_accel(m, x, a, h, nsub)
%FURUTA_STEP_ACCEL Acceleration-commanded plant (Eq. 10 of the paper): the motor imposes
%   theta1'' = a (constant over the step) and the pendulum responds. RK4 with nsub substeps
%   over h. Used by the simulated plant, the estimator and the delay compensation.
hh = h/nsub;
for n = 1:nsub
    k1 = f(m, x, a);
    k2 = f(m, x + hh/2*k1, a);
    k3 = f(m, x + hh/2*k2, a);
    k4 = f(m, x + hh*k3, a);
    x = x + hh/6*(k1 + 2*k2 + 2*k3 + k4);
end
end

function dx = f(m, x, a)
s = sin(x(2)); c = cos(x(2));
r2 = -m.mu2*x(4) + 0.5*m.beta*x(3)^2*sin(2*x(2)) + m.eta*s;
if m.tc2 ~= 0
    r2 = r2 - m.tc2*tanh(x(4)/0.01);
end
dx = [x(3); x(4); a; (r2 - m.gamma*c*a)/m.delta];
end
