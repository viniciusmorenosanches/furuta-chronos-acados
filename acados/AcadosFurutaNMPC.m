classdef AcadosFurutaNMPC < handle
%ACADOSFURUTANMPC Nonlinear NMPC of the Furuta pendulum in acados (SQP + HPIPM), common interface.
%
%   nmpc = AcadosFurutaNMPC(cfg)          generates/builds the solver (acados_furuta_ocp)
%   nmpc = AcadosFurutaNMPC(cfg, solver)  reuses an existing AcadosOcpSolver
%   nmpc.reset(x0);  [u, info] = nmpc.step(x, ref);
%
%   Same handling as embedded/common/mpc_acados.c: initial guess = shifted previous prediction; if the
%   QP fails (MINSTEP / QP_FAILURE), it restarts cold (x at rest at x0, u = 0) and solves again.
%
%   info.tc_ms: wall-clock time of solve() (the MEX calls that solve the NLP);
%   info.tc_int_ms: time measured by acados itself (time_tot), without the MEX overhead.

    properties
        name = 'acados'
        solver
        N
        m
        U
        S
        u_prev = 0
        first = true
        ref_now = NaN(4,1)
        u_min
        u_max
    end

    methods
        function obj = AcadosFurutaNMPC(cfg, solver)
            if nargin < 2 || isempty(solver)
                solver = acados_furuta_ocp(cfg);
            end
            obj.solver = solver;
            obj.name = cfg.acados.label;
            obj.N = cfg.mpc.N;
            obj.m = furuta_lumped(cfg.phys, cfg.mpc.dtheta_max);
            obj.m.Ts = cfg.mpc.Ts;
            obj.u_min = cfg.mpc.u_min;
            obj.u_max = cfg.mpc.u_max;
        end

        function reset(obj, x0)
            % initial iterate (like mpc_cria): u = 0 and a NONLINEAR rollout (the rollout of
            % the qLPV model frozen near the top blows up and SQP does not converge from it)
            N = obj.N;
            obj.u_prev = 0;
            obj.first = true;
            obj.ref_now = NaN(4,1);
            obj.U = zeros(1, N);
            obj.S = zeros(4, N);
            xk = x0(:);
            for k = 1:N
                xk = rk4_torque(obj.m, xk, 0, obj.m.Ts, 4);
                obj.S(:,k) = xk;
            end
            obj.solver.reset();
        end

        function [u, info] = step(obj, x, ref)
            N = obj.N;
            if ~obj.first                        % warm start: shifted previous prediction
                obj.S(:,1:N-1) = obj.S(:,2:N);
                obj.U(1:N-1) = obj.U(2:N);
                obj.U(N) = obj.U(N-1);
            end
            x0 = [x(:); obj.u_prev];
            s = obj.solver;
            s.set('constr_x0', x0);
            if any(ref(:) ~= obj.ref_now)        % the reference only changes at the step
                for k = 0:N-1
                    s.set('cost_y_ref', [ref(:); 0], k);
                end
                s.set('cost_y_ref', ref(:), N);
                obj.ref_now = ref(:);
            end
            s.set('init_x', [x0, [obj.S; obj.U]]);
            s.set('init_u', obj.U);

            t0 = tic;
            s.solve();
            tc = toc(t0);
            st = s.get('status');
            tint = s.get('time_tot');
            nqp = s.get('sqp_iter');
            nit = sum_qp_iter(s);
            if st == 3 || st == 4                % MINSTEP / QP_FAILURE: restart cold
                s.reset();
                s.set('init_x', repmat(x0, 1, N+1));
                s.set('init_u', zeros(1, N));
                t0 = tic;
                s.solve();
                tc = tc + toc(t0);
                st = s.get('status');
                tint = tint + s.get('time_tot');
                nqp = nqp + s.get('sqp_iter');
                nit = nit + sum_qp_iter(s);
            end

            Ux = s.get('u');
            Xx = s.get('x');
            fin = st ~= 1 && all(isfinite(Ux(:))) && all(isfinite(Xx(:)));
            if fin
                obj.U = reshape(Ux, 1, N);
                obj.S = Xx(1:4, 2:N+1);
                u = min(max(obj.U(1), obj.u_min), obj.u_max);
            else                                  % after NaN: reset the iterate
                s.reset();
                obj.U = zeros(1, N);
                obj.S = repmat(x(:), 1, N);
                u = 0;
            end
            obj.u_prev = u;
            obj.first = false;
            info = struct('n_qp', nqp, 'n_it', nit, 'finite', fin, ...
                          'tc_ms', 1e3*tc, 'tc_int_ms', 1e3*tint, 'status', st, 'P_norm', NaN);
        end
    end
end

function n = sum_qp_iter(s)
% HPIPM iterations summed over the SQP iterations
try
    q = s.get('qp_iter_all');           % = get('stat') column 7; row 1 = iterate 0
    n = sum(q(2:end));
catch
    n = NaN;
end
end

function x = rk4_torque(m, x, u, h0, nsub)
h = h0/nsub;
for i = 1:nsub
    k1 = furuta_ode(m, x, u);
    k2 = furuta_ode(m, x + h/2*k1, u);
    k3 = furuta_ode(m, x + h/2*k2, u);
    k4 = furuta_ode(m, x + h*k3, u);
    x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end
