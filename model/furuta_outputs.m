function [Cy, Dy] = furuta_outputs(m, x) %#codegen
%FURUTA_OUTPUTS Constrained outputs in qLPV form (Eq. 12 of the paper; modelo_saidas in C).
%
%   [Cy, Dy] = FURUTA_OUTPUTS(m, x): [a; tau] = Cy*x + Dy*u with the rho of state x
%     a   = theta1'' imposed on the arm (1st row of the model with the virtual arm, Eq. 11)
%     tau = torque the stepper motor must deliver (1st row with the REAL arm: alpha_r,
%           mu1_r), with theta2'' taken from the 2nd row.
%   Cy is 2x4, Dy is 2x1.

r = furuta_rho(m, x);
Ca = [0, r(1), r(3), r(4)];
Da = r(7);

th2 = x(2);
d1 = min(max(x(3), -m.vmax), m.vmax);
d2 = min(max(x(4), -m.vmax), m.vmax);
s = sin(th2); c = cos(th2); s2 = sin(2*th2);
if abs(th2) < 1e-4
    t2 = th2*th2;
    sc = 1 - t2/6 + t2*t2/120 - t2*t2*t2/5040;
else
    sc = s/th2;
end
be = m.beta; ga = m.gamma; de = m.delta; et = m.eta;
ka = m.alpha_r + be*s*s - ga*ga*c*c/de;
f1 = ga*c*et*sc/de;
f3 = m.mu1_r + be*s2*d2 + ga*be*c*s2*d1/(2*de);
f4 = -ga*c*m.mu2/de - ga*s*d2;
Ct = [0, f1 + ka*Ca(2), f3 + ka*Ca(3), f4 + ka*Ca(4)];
Dt = ka*Da;

Cy = [Ca; Ct];
Dy = [Da; Dt];
end
