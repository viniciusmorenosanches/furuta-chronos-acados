function [mpc, dat] = chronos_furuta_build(cfg, file)
%CHRONOS_FURUTA_BUILD Builds the qLPV NMPC of the Furuta pendulum with the CHRONOS API (offline).
%
%   [mpc, dat] = CHRONOS_FURUTA_BUILD(cfg) uses only the public functions of canonical CHRONOS
%   (github.com/arielmb94/CHRONOS-MPC, branch main) to define the problem of the simulation study:
%
%     min  sum_{k=1}^{N-1} 1/2||x_k - r||^2_Q + 1/2||x_N - r||^2_Q + ||x_N - r||^2_P
%          + sum_{k=0}^{N-1} 1/2 Rdu (u_k - u_{k-1})^2  + L1 slacks
%     s.t. x_{k+1} = A(rho_k) x_k + B(rho_k) u_k             (qLPV, exact ZOH)
%          u_min <= u_k <= u_max,  du_min <= du_k <= du_max   (hard)
%          theta1, dtheta1, dtheta2 in a box                  (soft, L1 slack)
%          |a_k| <= a_max, |tau_k| <= tau_max, [a; tau] = Cy(rho) x + Dy(rho) u  (soft)
%
%   The terminal P is the DLQR of the model frozen upright. The matrices A, B, Cy, Dy are
%   updated at every QP in CHRONOS_FURUTA_STEP (rho loop).
%
%   CHRONOS_FURUTA_BUILD(cfg, file) also saves {mpc, dat} to 'file' (.mat), read as a
%   compile-time constant by CHRONOS_FURUTA_STEP (coder.load).

if nargin < 1 || isempty(cfg), cfg = furuta_config(); end
c = cfg.mpc;
N = c.N; Ts = c.Ts;
m = furuta_lumped(cfg.phys, c.dtheta_max);

% State the controller starts from (theta2 as seen by the controller: side -1 -> -pi).
x0 = [0; cfg.scenario.side*pi; 0; 0];
u_prev0 = 0;

% Model frozen at x0 (the rho loop replaces A, B at every QP)
[A0, B0] = furuta_zoh(furuta_rho(m, x0), Ts);

mpc = init_chronos_mpc(N);
mpc.max_iter = cfg.chronos.max_iter;
mpc = init_mpc_dynamics(mpc, A0, B0, []);          % tracking output y = x

% Costs
mpc = init_mpc_Tracking_cost(mpc, diag(c.Q));
mpc = init_mpc_ControlRate_cost(mpc, c.Rdu);

% Hard constraints on u and du
mpc = init_mpc_control_cnstr(mpc, c.u_min, c.u_max);
mpc = init_mpc_control_rate_cnstr(mpc, c.du_min, c.du_max);

% States: soft (theta2 effectively unbounded, like BIG in the C code)
smin = [c.theta1_min; -c.theta2_big; -c.dtheta_max; -c.dtheta_max];
smax = [c.theta1_max;  c.theta2_big;  c.dtheta_max;  c.dtheta_max];
qv   = [c.qv_theta1; c.qv_theta1; c.qv_dtheta; c.qv_dtheta];
mpc = init_mpc_state_cnstr(mpc, smin, smax, qv, qv);

% Actuator constraints as custom constraints: h = Ch x + Dh u (soft)
[Cy, Dy] = furuta_outputs(m, x0);
hlim = [c.a_max; c.tau_max];
qvh  = [c.qv_a; c.qv_tau];
if ~isfield(c, 'actuator_in_qp') || c.actuator_in_qp
    mpc = init_mpc_custom_cnstr(mpc, Cy, Dy, [], [], -hlim, hlim, qvh, qvh);
end

% Terminal: DLQR upright (P), cost (x_N - r)' P (x_N - r)
[At, Bt] = furuta_zoh(furuta_rho(m, zeros(4,1)), Ts);
[~, P] = dlqr(At, Bt, diag(c.Q), c.Ru_lqr);
mpc = init_mpc_ter_ingredients(mpc, P, true);

mpc = build_chronos_mpc(mpc, x0, u_prev0, [], [], []);

% Data of the rho loop (compile-time constants)
dat.N = N;
dat.Ts = Ts;
dat.l_max = cfg.chronos.l_max;
dat.eps_rho = cfg.chronos.eps_rho;
dat.rho_avg = logical(cfg.chronos.rho_avg);
dat.u_min = c.u_min;
dat.u_max = c.u_max;
dat.m = m;
dat.actuator = ~isfield(c, 'actuator_in_qp') || c.actuator_in_qp;   % a, tau in the QP
% rho set (saturation of the Taylor method): range of f_rho over a grid of
% theta2 in [-3pi, 3pi] and velocities in [-dtheta_max, dtheta_max] (theta1 does not enter)
[t2, d1, d2] = ndgrid(linspace(-3*pi, 3*pi, 241), linspace(-1, 1, 21)*c.dtheta_max, ...
                      linspace(-1, 1, 21)*c.dtheta_max);
R = zeros(8, numel(t2));
for i = 1:numel(t2)
    R(:,i) = furuta_rho(m, [0; t2(i); d1(i); d2(i)]);
end
dat.rho_min = min(R, [], 2);
dat.rho_max = max(R, [], 2);

if nargin >= 2 && ~isempty(file)
    save(file, 'mpc', 'dat');
end
end
