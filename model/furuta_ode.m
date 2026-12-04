function dx = furuta_ode(m, x, u)
%FURUTA_ODE Nonlinear dynamics with torque u on the arm (Eq. 7 of the paper; modelo_ode in C).
%
%   dx = FURUTA_ODE(m, x, u). With m.tc2 > 0 it includes dry (smoothed Coulomb) friction on
%   the pendulum.

s = sin(x(2)); c = cos(x(2)); s2 = sin(2*x(2));
d1 = x(3); d2 = x(4);
M11 = m.alpha + m.beta*s*s; M12 = m.gamma*c; M22 = m.delta;
N11 = m.beta*d2*s2; N12 = -m.gamma*d2*s; N21 = -0.5*m.beta*d1*s2;
r1 = u - m.mu1*d1 - (N11*d1 + N12*d2);
r2 = -m.mu2*d2 - N21*d1 + m.eta*s - m.tc2*tanh(d2/0.01);
det = M11*M22 - M12*M12;
dx = [d1; d2; (M22*r1 - M12*r2)/det; (-M12*r1 + M11*r2)/det];
end
