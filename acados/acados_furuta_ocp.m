function solver = acados_furuta_ocp(cfg, opts)
%ACADOS_FURUTA_OCP Generates and builds the Furuta NMPC in acados (full nonlinear model).
%
%   solver = ACADOS_FURUTA_OCP(cfg) returns an AcadosOcpSolver with the SAME problem as
%   CHRONOS (cost, N, Ts, limits, terminal P), replacing the qLPV model by the nonlinear
%   dynamics. It is the MATLAB version of embedded/common/acados/gera.py + embedded/common/mpc_acados.c
%   (branch acados):
%
%     state     x = (theta1, theta2, dtheta1, dtheta2, u_prev): u_prev = u of the previous stage
%     input     u (torque on the virtual arm)
%     dynamics  discrete: RK4 (cfg.acados.nsub substeps) of furuta_ode over Ts; u_prev+ = u
%     cost      LINEAR_LS, 1/2||y - yref||^2_W:
%                 stage 0:          y = u - u_prev (du only, x_0 is fixed)
%                 stages 1..N-1:    y = (x, u - u_prev), W = diag(Q, Rdu)
%                 terminal:         y = x, W_e = diag(Q) + 2P  (= 1/2||.||_Q + ||.||_P)
%     constr.   u and du hard; theta1, dtheta1, dtheta2 soft (L1);
%               |a(x,u)| <= a_max and |tau(x,u)| <= tau_max soft (L1), exact (nonlinear)
%     solver    SQP or SQP_RTI (Gauss-Newton + Levenberg-Marquardt), QP in HPIPM
%
%   The C code goes to acados/generated/<cfg.acados.name>/ (acados always generates C; the
%   MATLAB interface is a MEX). opts: extra fields for AcadosOcpSolver, e.g.
%   struct('generate', false, 'build', false) reuses the generated code if the formulation
%   did not change.

import casadi.*
if nargin < 1 || isempty(cfg), cfg = furuta_config(); end
c = cfg.mpc; o = cfg.acados;
N = c.N; Ts = c.Ts;
m = furuta_lumped(cfg.phys, c.dtheta_max);

root = fileparts(fileparts(mfilename('fullpath')));
gen = fullfile(root, 'acados', 'generated', o.name);
if ~exist(gen, 'dir'), mkdir(gen); end
if nargin < 2, opts = struct(); end

%% Model
x = SX.sym('x', 5);
u = SX.sym('u', 1);
xs = x(1:4);
h = Ts/o.nsub;
for i = 1:o.nsub      % RK4, u constant over the stage
    k1 = furuta_ode(m, xs, u);
    k2 = furuta_ode(m, xs + h/2*k1, u);
    k3 = furuta_ode(m, xs + h/2*k2, u);
    k4 = furuta_ode(m, xs + h*k3, u);
    xs = xs + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
model = AcadosModel();
model.name = o.name;
model.x = x;
model.u = u;
model.disc_dyn_expr = [xs; u];
% actuator constraints at the start of the stage: a = theta1'' and motor tau
hx = [accel(m, x(1:4), u); torque(m, x(1:4), u)];
model.con_h_expr_0 = hx;
model.con_h_expr = hx;

ocp = AcadosOcp();
ocp.model = model;
% Explicit name: without it acados names the OCP after the MD5 hash of the formulation
% (hash_struct), which uses Java. Without Java (matlab -batch/-nojvm) the hash is empty and
% get_id does ''(1:8), which crashes MATLAB R2026b ("std::exception: invalid vector subscript").
ocp.name = o.name;

%% Options
so = ocp.solver_options;
so.N_horizon = N;
so.tf = N*Ts;
so.integrator_type = 'DISCRETE';
so.nlp_solver_type = o.type;          % 'SQP_RTI' (1 iteration per sample) or 'SQP'
so.nlp_solver_max_iter = o.max_iter;
so.hessian_approx = 'GAUSS_NEWTON';
so.levenberg_marquardt = o.lm;
so.qp_solver = o.qp_solver;
so.qp_solver_iter_max = o.qp_iter_max;
if ~isempty(o.cond_N), so.qp_solver_cond_N = o.cond_N; end   % stages after partial condensing
so.hpipm_mode = o.hpipm_mode;
so.qp_solver_warm_start = o.qp_warm;
so.nlp_solver_tol_stat = o.tol;
so.nlp_solver_tol_eq = o.tol;
so.nlp_solver_tol_ineq = o.tol;
so.nlp_solver_tol_comp = o.tol;
so.cost_scaling = ones(N+1, 1);   % no automatic scaling by Ts (same weights as CHRONOS)
so.print_level = 0;
if isfield(cfg, 'build') && ~isempty(cfg.build.cflags)
    % generated solver and model functions (BLASFEO/HPIPM: see install_acados)
    ocp.code_gen_options.ext_fun_compile_flags = cfg.build.cflags;
end

%% Cost
[At, Bt] = furuta_zoh(furuta_rho(m, zeros(4,1)), Ts);
[~, P] = dlqr(At, Bt, diag(c.Q), c.Ru_lqr);       % the same P as CHRONOS

Vx = [eye(4), zeros(4,1); 0 0 0 0 -1];
Vu = [zeros(4,1); 1];
cost = ocp.cost;
cost.cost_type_0 = 'LINEAR_LS';
cost.cost_type   = 'LINEAR_LS';
cost.cost_type_e = 'LINEAR_LS';
cost.Vx_0 = Vx;  cost.Vu_0 = Vu;  cost.W_0 = diag([0 0 0 0 c.Rdu]);  cost.yref_0 = zeros(5,1);
cost.Vx   = Vx;  cost.Vu   = Vu;  cost.W   = diag([c.Q c.Rdu]);      cost.yref   = zeros(5,1);
cost.Vx_e = [eye(4), zeros(4,1)];  cost.W_e = diag(c.Q) + 2*P;      cost.yref_e = zeros(4,1);

%% Constraints
k = ocp.constraints;
k.x0 = [0; cfg.scenario.side*pi; 0; 0; 0];
k.idxbu = 0;  k.lbu = c.u_min;  k.ubu = c.u_max;
k.C = [0 0 0 0 -1];  k.D = 1;  k.lg = c.du_min;  k.ug = c.du_max;     % du = u - u_prev
hlim = [c.a_max; c.tau_max];
k.lh_0 = -hlim;  k.uh_0 = hlim;
k.lh   = -hlim;  k.uh   = hlim;
ib = [0 2 3];                                         % theta1, dtheta1, dtheta2
lb = [c.theta1_min; -c.dtheta_max; -c.dtheta_max];
ub = [c.theta1_max;  c.dtheta_max;  c.dtheta_max];
k.idxbx = ib;    k.lbx = lb;    k.ubx = ub;    k.idxsbx = 0:2;
k.idxbx_e = ib;  k.lbx_e = lb;  k.ubx_e = ub;  k.idxsbx_e = 0:2;
k.idxsh_0 = 0:1;
k.idxsh = 0:1;

% L1 slack weights, in acados order: [sbx, sh] (stages 1..N-1), [sh] (0), [sbx] (N)
zx = [c.qv_theta1; c.qv_dtheta; c.qv_dtheta];
zh = [c.qv_a; c.qv_tau];
cost.zl_0 = zh;        cost.zu_0 = zh;        cost.Zl_0 = zeros(2,1);  cost.Zu_0 = zeros(2,1);
cost.zl   = [zx; zh];  cost.zu   = [zx; zh];  cost.Zl   = zeros(5,1);  cost.Zu   = zeros(5,1);
cost.zl_e = zx;        cost.zu_e = zx;        cost.Zl_e = zeros(3,1);  cost.Zu_e = zeros(3,1);

%% Code generation and build
ocp.code_gen_options.code_export_directory = fullfile(gen, 'c_generated_code');
ocp.code_gen_options.json_file = [o.name '_ocp.json'];
opts.output_dir = fullfile(gen, 'build');
before = pwd;
restore = onCleanup(@() cd(before));
cd(gen);
solver = AcadosOcpSolver(ocp, opts);
end

function a = accel(m, x, u)
% theta1'' produced by the virtual torque u (= a in CHRONOS, without the qLPV velocity saturation)
dx = furuta_ode(m, x, u);
a = dx(3);
end

function tau = torque(m, x, u)
% motor torque (REAL arm), with theta2'' from the 2nd row of the model (gera.py: torque)
th2 = x(2); d1 = x(3); d2 = x(4);
s = sin(th2); c = cos(th2); s2 = sin(2*th2);
a = accel(m, x, u);
dd2 = (-m.mu2*d2 + 0.5*m.beta*d1*d1*s2 + m.eta*s - m.gamma*c*a)/m.delta;
tau = (m.alpha_r + m.beta*s*s)*a + m.gamma*c*dd2 + m.mu1_r*d1 + m.beta*s2*d1*d2 - m.gamma*s*d2*d2;
end
