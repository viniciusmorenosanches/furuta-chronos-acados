function mpc = chronos_reinit_slacks(mpc, x_prev, u_prev) %#codegen
%CHRONOS_REINIT_SLACKS Inequality slacks consistent with the current iterate (u, xu, x).
%
%   Same computation as initialize_inequality_slacks (a local function of CHRONOS's
%   build_chronos_mpc.m, not reachable from outside): after replacing the model and the
%   initial iterate in the rho loop, the slacks g, v must be recomputed before MPC_SOLVE
%   (the project's C code does the same in chronos_reinicia_folgas).

mpc = get_mpc_variables(mpc, mpc.has_du, mpc.tracking_cost, mpc.has_y_cnstr, ...
                        mpc.has_h_cnstr, mpc.quad_custom_cost, mpc.lin_custom_cost, ...
                        x_prev, u_prev);

if isempty(mpc.g_0) && isempty(mpc.g_k) && isempty(mpc.g_ter)
    return
end

mpc.g_0(:) = 0;
mpc.g_k(:,:) = 0;
mpc.g_ter(:) = 0;
mpc.v_0(:) = 0;
mpc.v_k(:,:) = 0;
mpc.v_ter(:) = 0;
mpc = inequality_residuals(mpc, mpc.g_0, mpc.g_k, mpc.g_ter, ...
    mpc.has_x_cnstr, mpc.has_u_cnstr, mpc.has_du_cnstr, ...
    mpc.has_y_cnstr, mpc.has_h_cnstr);

[mpc.g_0, mpc.v_0] = slacks_local(mpc.g_0, mpc.v_0, mpc.ri_0, mpc.v_rows_0, mpc.slack_epsilon);
[mpc.g_k, mpc.v_k] = slacks_local(mpc.g_k, mpc.v_k, mpc.ri_k, mpc.v_rows_k, mpc.slack_epsilon);

mpc.g_ter(:) = max(-mpc.ri_ter, mpc.slack_epsilon);
if ~isempty(mpc.v_ter)
    mpc.g_ter(:) = mpc.slack_epsilon + max(-mpc.ri_ter, 0);
    mpc.v_ter(:) = mpc.slack_epsilon + max(mpc.ri_ter, 0);
end

mpc = inequality_residuals(mpc, mpc.g_0, mpc.g_k, mpc.g_ter, ...
    mpc.has_x_cnstr, mpc.has_u_cnstr, mpc.has_du_cnstr, ...
    mpc.has_y_cnstr, mpc.has_h_cnstr);
end

function [g, v] = slacks_local(g, v, ri, v_rows, epsilon)
g(:,:) = max(-ri, epsilon);
if ~isempty(v)
    ri_soft = ri(v_rows,:);
    g(v_rows,:) = epsilon + max(-ri_soft, 0);
    v(:,:) = epsilon + max(ri_soft, 0);
end
end
