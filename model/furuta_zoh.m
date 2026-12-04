function [A, B] = furuta_zoh(rho, h) %#codegen
%FURUTA_ZOH Exact ZOH discretisation of the qLPV model frozen at rho (Eq. 9 of the paper).
%
%   [A, B] = FURUTA_ZOH(rho, h): [A B; 0 1] = expm(h [Ac(rho) Bc(rho); 0 0]).

M = zeros(5,5);
M(1,3) = 1;  M(2,4) = 1;
M(3,2) = rho(1); M(3,3) = rho(3); M(3,4) = rho(4); M(3,5) = rho(7);
M(4,2) = rho(2); M(4,3) = rho(5); M(4,4) = rho(6); M(4,5) = rho(8);
E = expm(h*M);
A = E(1:4,1:4);
B = E(1:4,5);
end
