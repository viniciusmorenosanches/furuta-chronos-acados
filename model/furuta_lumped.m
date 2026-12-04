function m = furuta_lumped(phys, vmax)
%FURUTA_LUMPED Lumped parameters of the Furuta pendulum (Sec. 4 of the paper; comum/modelo.c).
%
%   m = FURUTA_LUMPED(phys, vmax): alpha = I1 + m2 L1^2, beta = m2 l2^2, gamma = m2 L1 l2,
%   delta = I2 + m2 l2^2, eta = m2 g l2; real arm alpha_r = I1_real + m2 L1^2.
%   vmax: velocity saturation inside f_rho (keeps the scheduling set compact).
%   tc2 (pendulum dry friction) is 0 in the controller model.

m.alpha = phys.I1 + phys.m2*phys.L1^2;
m.beta  = phys.m2*phys.l2^2;
m.gamma = phys.m2*phys.L1*phys.l2;
m.delta = phys.I2 + phys.m2*phys.l2^2;
m.eta   = phys.m2*phys.g*phys.l2;
m.mu1   = phys.mu1;
m.mu2   = phys.mu2;
m.alpha_r = phys.I1_real + phys.m2*phys.L1^2;
m.mu1_r = phys.mu1_real;
m.vmax  = vmax;
m.tc2   = 0;
end
