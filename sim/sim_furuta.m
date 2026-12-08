function L = sim_furuta(cfg, nmpc, seed)
%SIM_FURUTA Simulated closed loop: ESP32 controller + NMPC (CHRONOS or acados) + plant.
%
%   L = SIM_FURUTA(cfg, nmpc, seed)
%     nmpc - ChronosFurutaNMPC or AcadosFurutaNMPC (methods reset(x0) and step(x, ref))
%     seed - > 0 perturbs theta2(0) by +-cfg.plant.pert_th2/2 (rng(seed)); 0 = exact x0
%
%   Reproduces the embedded loop (embedded/common/controlador.c + embedded/common/planta.c):
%     - acceleration-commanded plant (the stepper motor imposes theta1''), 1 kHz firmware
%       loop (saturates a and v, brakes before the arm limit), fixed one-period delay
%       (the control input computed at sample k acts on [k+1, k+2]);
%     - measurements: theta1 and dtheta1 from the step count / commanded velocity, theta2
%       from the encoder, dtheta2 from the 40 Hz firmware observer;
%     - controller: model-based dtheta2 estimator, delay compensation (predicts the state
%       20 ms ahead), initial open-loop kick, NMPC, u -> a = theta1''.
%   Only the NMPC changes between solvers; the rest of the loop is identical.
%
%   L (struct of vectors, one column per sample):
%     t, x (4xK, as seen by the controller: theta2 = 0 upright), xr (4xK, true state),
%     ref (theta1), u, a, n_qp, n_it, tc_ms, tc_int_ms, status, P_norm (CHRONOS: norm of
%     the estimated scheduling trajectory), finite

if nargin < 3, seed = 0; end
e = cfg.scenario; pl = cfg.plant;
Ts = cfg.mpc.Ts;
K = round(e.duration/Ts);

% controller model (the MPC one) and plant model (plant friction)
mc = furuta_lumped(cfg.phys, cfg.mpc.dtheta_max);
fp = cfg.phys; fp.mu2 = pl.mu2;
mp = furuta_lumped(fp, cfg.mpc.dtheta_max);
mp.tc2 = pl.tc2;

%% plant
x = pl.x0(:);
if seed > 0
    rng(seed);
    x(2) = x(2) + pl.pert_th2*(rand - 0.5);
end
P.x = x;  P.v = x(3);  P.th1 = x(1);
P.th_est = x(2);  P.w_est = x(4);
P.a_queue = 0;                                 % control input that acts in the next period
P.q  = 0; if pl.enc_bits > 0, P.q = 2*pi/2^pl.enc_bits; end
P.pp = 0; if pl.steps_rev > 0, P.pp = pl.steps_rev/(2*pi); end
xm = x;                                        % what the controller measures

%% controller (controlador_cria)
C.off2 = 2*pi*floor(x(2)/(2*pi));              % swing-up: theta2 = pi down -> 0 upright
if e.side < 0, C.off2 = C.off2 + 2*pi; end     % side -1: start from -pi
C.est = []; C.a_app = 0; C.a_int = 0;
C.kick = e.kick_ms > 0;
nmpc.reset([x(1); x(2) - C.off2; x(3); x(4)]);

%% log
L.t = (0:K-1)*Ts;
L.x = NaN(4,K); L.xr = NaN(4,K); L.ref = NaN(1,K); L.u = NaN(1,K); L.a = NaN(1,K);
L.n_qp = NaN(1,K); L.n_it = NaN(1,K); L.tc_ms = NaN(1,K); L.tc_int_ms = NaN(1,K);
L.status = NaN(1,K); L.P_norm = NaN(1,K); L.finite = true;
L.solver = nmpc.name; L.seed = seed;

for k = 1:K
    t = (k-1)*Ts;
    [a, u, C, xv, ref, in] = controller_step(C, nmpc, xm, t, mc, e, Ts);
    L.x(:,k) = xv; L.xr(:,k) = P.x; L.ref(k) = ref(1); L.u(k) = u; L.a(k) = a;
    L.n_qp(k) = in.n_qp; L.n_it(k) = in.n_it; L.tc_ms(k) = in.tc_ms;
    L.tc_int_ms(k) = in.tc_int_ms; L.status(k) = in.status; L.P_norm(k) = in.P_norm;
    if ~in.finite
        L.finite = false;
        fprintf('  %s, seed %d: non-finite control at t = %.2f s\n', nmpc.name, seed, t);
        break;
    end
    % torque disturbance (approximated in acceleration: 1/alpha per N m)
    if t >= e.dist_t && t < e.dist_t + e.dist_dur
        a = a + e.dist_u/mc.alpha;
    end
    [P, xm] = plant_step(P, a, mp, pl, Ts);
end
end

%% ------------------------------------------------------------------------------------
function [a, u, C, x, ref, in] = controller_step(C, nmpc, x, t, m, e, Ts)
% embedded/common/controlador.c (controlador_passo), without trim, tilted table, re-referencing and rest
x(2) = x(2) - C.off2;
if e.estimator                                 % dtheta2 from the model and the applied theta1''
    if isempty(C.est)
        C.est = x;
    else
        C.est = furuta_step_accel(m, C.est, C.a_int, Ts, 10);
        innov = x(2) - C.est(2);
        C.est(1) = x(1); C.est(3) = x(3);
        C.est(2) = C.est(2) + e.est_L1*innov;
        C.est(4) = C.est(4) + e.est_L2*innov;
        x(4) = C.est(4);
    end
end
xc = x;                                        % delay compensation
if e.delay_comp > 0
    xc = furuta_step_accel(m, xc, C.a_app, e.delay_comp, 4);
end
ref = [e.theta1_ref; 0; 0; 0];
if t >= e.t_step, ref(1) = e.theta1_step; end

[u, in] = nmpc.step(xc, ref);
if in.finite
    a = furuta_accel_arm(m, xc, u);
else
    a = 0;
end

if C.kick                                      % initial open-loop kick
    done = t >= e.kick_ms*1e-3 - 1e-9;
    sgn = 1; if e.side < 0, sgn = -1; end
    if t < e.kick_ms*0.5e-3 - 1e-9
        a = e.kick_a*sgn;
    else
        a = -e.kick_a*sgn;
    end
    if done
        C.kick = false;                        % the MPC takes over at this very step
        if in.finite, a = furuta_accel_arm(m, xc, u); else, a = 0; end
    else
        u = 0;
    end
end
C.a_int = C.a_app;
C.a_app = a;
end

%% ------------------------------------------------------------------------------------
function [P, xm] = plant_step(P, a, m, pl, Ts)
% embedded/common/planta.c: 1 kHz firmware loop, rigid arm following the commanded velocity
if pl.period_delay
    a_app = P.a_queue;  P.a_queue = a;         % this sample's control input acts in the next period
else
    a_app = a;
end
nms = round(Ts*1e3);
for j = 1:nms
    ac = a_app;
    if pl.a_max > 0, ac = min(max(ac, -pl.a_max), pl.a_max); end
    v0 = P.v;
    v = v0 + ac*1e-3;
    if pl.arm_limit > 0 && pl.a_max > 0        % brakes before the software limit
        stop = v*v/(2*pl.a_max);
        if v > 0 && P.th1 + stop >= pl.arm_limit, v = max(v0 - pl.a_max*1e-3, 0); end
        if v < 0 && P.th1 - stop <= -pl.arm_limit, v = min(v0 + pl.a_max*1e-3, 0); end
    end
    if pl.v_max > 0, v = min(max(v, -pl.v_max), pl.v_max); end
    P.v = v;
    P.x = furuta_step_accel(m, P.x, (v - v0)*1e3, 1e-3, 1);
    P.x(3) = v;
    if P.pp > 0, P.th1 = floor(P.x(1)*P.pp)/P.pp; else, P.th1 = P.x(1); end
    ang = P.x(2);
    if P.q > 0, meas = P.q*floor(ang/P.q); else, meas = ang; end
    if pl.obs_hz > 0                           % firmware observer for dtheta2
        wn = 2*pi*pl.obs_hz; er = meas - P.th_est;
        P.th_est = P.th_est + 1e-3*(P.w_est + 2*wn*er);
        P.w_est = P.w_est + 1e-3*wn*wn*er;
    else
        P.w_est = P.x(4);
    end
end
xm = [P.th1; meas; P.v; P.w_est];
end
