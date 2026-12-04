function [u, info, U, S, P] = chronos_furuta_step(x, u_prev, ref, reset, method) %#codegen
%CHRONOS_FURUTA_STEP One step of the qLPV NMPC with CHRONOS (MATLAB Coder entry point).
%
%   [u, info, U, S, P] = CHRONOS_FURUTA_STEP(x, u_prev, ref, reset, method)
%     x      - measured state (4x1), theta2 = 0 upright
%     u_prev - virtual torque applied at the previous sample
%     ref    - reference (4x1), constant over the horizon (also the terminal one)
%     reset  - true reloads the built problem (chronos_furuta_data.mat)
%     method - estimate of the rho trajectory (Sec. 3 of the paper):
%                1 frozen      rho(k+j|k) = f(x(k)) over the whole horizon; 1 QP
%                2 warm-start  rho(k+j|k) = f(x(k+j|k-1)) (shifted previous prediction); 1 QP
%                3 Taylor      recursive Taylor extrapolation (Morato, Normey-Rico & Sename,
%                              IEEE TAC 2023; Morato's thesis, Sec. 3.6, Eqs. 3.39-3.45 and
%                              Alg. 1), as in compute_scheduling_taylor_recursive.m (CHRONOS,
%                              branch lpv_scheduling_functions). With the UNSHIFTED previous
%                              prediction s_i = x(k-1+i|k-1) and s_0 = x(k):
%                                rho_j = sat(f(s_{j-1}) + J_k (s_{j-1} - s_{j-2})),
%                              J_k = df/dx at x(k): the previous estimate of the preceding
%                              stage plus a first-order step along the predicted state
%                              increment; 1 QP
%                4 iterative   starts from warm-start and repeats QP + rho until
%                              ||dP||inf < eps_rho or l_max QPs (Picard)
%     u      - saturated virtual torque (0 if the solution is not finite)
%     info   - n_qp (QPs), n_it (summed Newton iterations), dP (iterative only), finite
%     U, S   - prediction: U (1xN) and S (4xN), S(:,k) = x(k|k)
%     P      - scheduling trajectory used in the last QP (8xN), P(:,j) = rho(k+j-1|k)
%
%   In every method: A_k, B_k = ZOH of the stage-averaged rho; constrained outputs
%   [a; tau] = Cy x + Dy u at the predicted state of the stage (frozen: at the measured one);
%   initial iterate = U and the rollout of U; slacks recomputed; CHRONOS mpc_solve.
%   At the first call (no previous prediction) all methods start frozen at x.
%
%   The problem (costs, constraints, terminal P) comes from CHRONOS_FURUTA_BUILD as a
%   compile-time constant, so the generated C has fixed sizes and no dynamic allocation.

persistent mpc dat first
if isempty(mpc) || reset
    D = coder.load('chronos_furuta_data.mat', 'mpc', 'dat');
    mpc = D.mpc;
    dat = D.dat;
    first = true;
end

N = dat.N;
m = dat.m;
info = struct('n_qp', 0, 'n_it', 0, 'dP', 0, 'finite', true);
iterative = method == 4;

% 1. warm start: shifted previous prediction
U = mpc.u;          % 1xN
S = mpc.x;          % 4xN
S0 = S;             % unshifted previous prediction (Taylor)
if ~first
    S(:,1:N-1) = S(:,2:N);
    U(:,1:N-1) = U(:,2:N);
    U(:,N) = U(:,N-1);
end

% 2. rho trajectory
P = zeros(8, N);
r0 = furuta_rho(m, x);
if first || method == 1
    for j = 1:N
        P(:,j) = r0;
    end
elseif method == 3
    % Taylor: rho on the (unshifted) previous prediction + J_k * predicted step
    J = rho_jacobian(m, x);
    P(:,1) = r0;
    xa = x;
    for j = 2:N
        xj = S0(:, j-1);
        P(:,j) = min(max(furuta_rho(m, xj) + J*(xj - xa), dat.rho_min), dat.rho_max);
        xa = xj;
    end
else
    P(:,:) = rho_trajectory(m, x, S, N);  % warm-start and 1st iteration of iterative
end

A  = zeros(4, 4, N);
B  = zeros(4, 1, N);
Ch = zeros(2, 4, N);
Dh = zeros(2, 1, N);
freeze_outputs = first || method == 1;

% 3. QP (and, for iterative, the rho loop)
while true
    % prediction model per stage (stage-averaged rho, Eq. 9)
    for j = 1:N
        if dat.rho_avg
            jn = min(j + 1, N);
            r = 0.5*(P(:,j) + P(:,jn));
        else
            r = P(:,j);
        end
        [A(:,:,j), B(:,:,j)] = furuta_zoh(r, dat.Ts);
    end
    mpc = update_mpc_dynamics(mpc, A, B, []);

    % constrained outputs [a; tau] at the state of each stage (stage 0: the measured one)
    if dat.actuator
        for j = 1:N
            if j == 1 || freeze_outputs
                xj = x;
            else
                xj = S(:, j-1);
            end
            [Ch(:,:,j), Dh(:,:,j)] = furuta_outputs(m, xj);
        end
        % CHRONOS stage 0: (Ch_0, Dh_0) with x_prev and u_0; stage k: (Ch_k, Dh_k) with x(k|k), u_k
        mpc.Ch_0(:,:) = Ch(:,:,1);
        mpc.Dh_0(:,:) = Dh(:,:,1);
        mpc.Ch(:,:,:) = Ch(:,:,2:N);
        mpc.Dh(:,:,:) = Dh(:,:,2:N);
    end

    % initial iterate: current U, states = rollout of U, consistent slacks
    mpc.u(:,:)  = U;
    mpc.xu(:,:) = U;
    mpc.x(:,:)  = rollout(A, B, x, U, N);
    mpc = chronos_reinit_slacks(mpc, x, u_prev);

    [~, mpc, it] = mpc_solve(mpc, x, u_prev, ref, ref, [], [], []);
    info.n_it = info.n_it + it;
    info.n_qp = info.n_qp + 1;
    U = mpc.u;
    S = mpc.x;

    if ~all(isfinite(U(:))) || ~all(isfinite(S(:)))
        info.finite = false;
        info.dP = Inf;
        break;
    end
    if ~iterative
        break;
    end

    Pn = rho_trajectory(m, x, S, N);
    info.dP = max(abs(Pn(:) - P(:)));
    if info.dP < dat.eps_rho || info.n_qp >= dat.l_max
        break;
    end
    P(:,:) = Pn;  % Picard: P <- T(P)
    freeze_outputs = false;
end

if info.finite
    u = min(max(U(1), dat.u_min), dat.u_max);
    first = false;
else
    u = 0;
    % broken iterate: restart from the built problem at the next call
    D2 = coder.load('chronos_furuta_data.mat', 'mpc');
    mpc = D2.mpc;
    first = true;
end
end

function P = rho_trajectory(m, x, S, N)
P = zeros(8, N);
P(:,1) = furuta_rho(m, x);
for j = 2:N
    P(:,j) = furuta_rho(m, S(:, j-1));
end
end

function J = rho_jacobian(m, x)
% df_rho/dx at x by central differences (theta1 does not enter f_rho)
J = zeros(8, 4);
for i = 2:4
    h = 1e-6*max(1, abs(x(i)));
    e = zeros(4,1); e(i) = h;
    J(:,i) = (furuta_rho(m, x + e) - furuta_rho(m, x - e))/(2*h);
end
end

function S = rollout(A, B, x, U, N)
S = zeros(4, N);
xk = x;
for k = 1:N
    xk = A(:,:,k)*xk + B(:,:,k)*U(k);
    S(:,k) = xk;
end
end
