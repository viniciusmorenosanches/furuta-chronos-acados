function rho = furuta_rho(m, x) %#codegen
%FURUTA_RHO Scheduling parameters rho = f_rho(x) (Eq. 8 of the paper).
%
%   rho = FURUTA_RHO(m, x), rho = [rho1; ...; rho8], with the velocities saturated at
%   +-m.vmax. With them, xdot = Ac(rho) x + Bc(rho) u exactly (for |dtheta| <= vmax):
%
%       Ac = [0 0    1    0  ;      Bc = [0;
%             0 0    0    1  ;            0;
%             0 rho1 rho3 rho4;           rho7;
%             0 rho2 rho5 rho6];          rho8]

th2  = x(2);
dth1 = min(max(x(3), -m.vmax), m.vmax);
dth2 = min(max(x(4), -m.vmax), m.vmax);
s = sin(th2); c = cos(th2); s2 = sin(2*th2); sc = sinc_u(th2);
al = m.alpha; be = m.beta; ga = m.gamma; de = m.delta; et = m.eta;
a  = al + be*s*s;
D  = a*de - ga*ga*c*c;           % det M(q) > 0 for every theta2

rho = zeros(8,1);
rho(1) = -ga*et*c*sc/D;
rho(2) =  a*et*sc/D;
rho(3) = (-de*be*s2*dth2 - de*m.mu1 - ga*be*s*c*c*dth1)/D;
rho(4) = ( de*ga*s*dth2 + ga*c*m.mu2)/D;
rho(5) = ( ga*be*c*s2*dth2 + ga*c*m.mu1 + a*be*s*c*dth1)/D;
rho(6) = (-ga*ga*c*s*dth2 - a*m.mu2)/D;
rho(7) =  de/D;
rho(8) = -ga*c/D;
end

function y = sinc_u(th)
% unnormalised sinc, with a series expansion near 0 (as in modelo.c)
if abs(th) < 1e-4
    t2 = th*th;
    y = 1 - t2/6 + t2*t2/120 - t2*t2*t2/5040;
else
    y = sin(th)/th;
end
end
