function cfg = furuta_config()
%FURUTA_CONFIG Single configuration of the CHRONOS x acados comparison (simulation).
%
%   cfg = FURUTA_CONFIG() returns a struct with:
%     cfg.phys     - physical parameters (identified pendulum + virtual arm)
%     cfg.mpc      - optimisation problem SHARED by both solvers (N, Ts, weights, limits)
%     cfg.chronos  - CHRONOS options (rho loop, Newton)
%     cfg.acados   - acados options (SQP, HPIPM, Levenberg-Marquardt)
%     cfg.build    - C compiler flags of the generated code (both solvers)
%     cfg.scenario - experiment (duration, theta1 step, initial kick, estimator, delay)
%     cfg.plant    - simulated plant (acceleration-commanded, like the hardware)
%
%   Source of the values: repository furuta_pendulum_with_chronos, branch "acados",
%   comum/furuta.ini + simulacao/compara.py (dictionaries CUSTO and PLANTA), which produced
%   Table 3 of the paper (Sec. 5.1). Where the paper and the .ini differ, it is commented.
%
%   State x = [theta1; theta2; dtheta1; dtheta2], theta2 = 0 upright.
%   NMPC input: u = torque on the VIRTUAL arm [N m] (Sec. 4.2 of the paper); the stepper
%   motor receives the acceleration a = theta1'' = rho1*theta2 + rho3*dtheta1 + rho4*dtheta2 + rho7*u.
%
%   To change the comparison, edit this file and run compare_chronos_acados.m again: both
%   solvers are regenerated (CHRONOS codegen and acados code) from this struct.

%% Physical parameters (Sec. 4.4 of the paper; comum/furuta.ini [fisico])
phys.L1  = 0.073;      % arm: motor axis to the pendulum mid-plane [m] (measured)
phys.m2  = 0.0133;     % pendulum mass [kg]
phys.l2  = 0.084;      % pivot -> centre of mass [m] (static balance)
phys.I2  = 3.30e-5;    % pendulum inertia [kg m^2] (free oscillation)
phys.mu2 = 3.0e-4;     % pendulum viscous friction IN THE MPC MODEL [N m s/rad]
                       % (the paper identifies 1.85e-4; the .ini uses 3e-4 as a tuning
                       %  equivalent, because the real friction is dry). Use 1.85e-4 if preferred.
phys.I1  = 5e-3;       % VIRTUAL arm (design parameter, Sec. 4.2)
phys.mu1 = 1e-3;       % VIRTUAL arm
phys.I1_real  = 2.6e-4;% REAL arm (rotor + arm + shaft): only in the motor torque (Sec. 4.3)
phys.mu1_real = 0;
phys.g   = 9.81;

%% Shared optimisation problem (Sec. 5.1; compara.py CUSTO)
mpc.Ts  = 0.02;                 % [s]
mpc.N   = 40;                   % horizon (0.8 s, uniform step)
mpc.Q   = [10 100 10 1];        % diagonal of the state cost 1/2||x - ref||^2_Q
mpc.Rdu = 750;                  % cost 1/2 Rdu du^2
mpc.Ru_lqr = 1;                 % R of the terminal-cost DLQR (P from dlqr(A0,B0,diag(Q),Ru_lqr))
mpc.u_min = -2.5;  mpc.u_max = 2.5;      % virtual torque, hard
mpc.du_min = -10;  mpc.du_max = 10;      % change of u per sample, hard
mpc.theta1_min = -1.46; mpc.theta1_max = 1.46;  % arm travel, soft
mpc.dtheta_max = 25;            % |dtheta1|, |dtheta2| soft [rad/s] (= V_MAX of the firmware);
                                % also the velocity saturation inside f_rho (Sec. 4)
mpc.theta2_big = 1e3;           % theta2 "unbounded" (like BIG in the C code)
mpc.qv_theta1 = 1e5;            % L1 weight of the theta1 slack
mpc.qv_dtheta = 1e3;            % L1 weight of the dtheta1, dtheta2 slacks
% Nonlinear actuator constraints (Sec. 4.3): |a| <= a_max, |tau| <= tau_max.
% In BOTH solvers they are SOFT constraints with the same L1 weights
% (acados: con_h slacks; CHRONOS: custom constraints, which are soft).
mpc.a_max   = 300;   mpc.qv_a   = 1e3;   % [rad/s^2]
mpc.tau_max = 0.41;  mpc.qv_tau = 1e5;   % [N m] (holding torque of the NEMA 17)

%% CHRONOS (qLPV + estimate of the rho trajectory, Sec. 3)
chronos.method  = 'iterative';  % rho trajectory (Sec. 3): frozen | warm-start | Taylor | iterative
chronos.l_max   = 5;       % max. QPs per sample (iterative only)
chronos.eps_rho = 1e-3;    % ||P^{l+1} - P^l||_inf < eps_rho
chronos.rho_avg = true;    % stage rho = mean of the rho at the start and end of the stage (Eq. 9)
chronos.max_iter = 100;    % cap on Newton iterations per QP. Newton stops earlier, on the
                           % Newton decrement (mpc.eps = 1e-4, CHRONOS default), at ~15-20.
                           % With the default cap of 10 the QP does not converge (the a and tau
                           % constraints are soft in canonical CHRONOS; in the C port they
                           % were hard) and the pendulum does not stay up. With 30,
                           % warm-start and Taylor still fail.

%% C compiler flags of the generated code ('' = MATLAB/acados default, -O2)
% Applied to the CHRONOS MEX (MATLAB Coder) and to the acados generated solver and model
% functions (BLASFEO/HPIPM are built separately, see install_acados). The assembler option
% works around a MinGW-w64 GCC bug on Windows: with AVX (-march=native) GCC can emit aligned
% 32-byte vector moves to a stack that is only 16-byte aligned, which crashes the acados
% solver at creation. It only turns aligned vector moves into unaligned ones.
build.cflags = '-O3 -march=native -Wa,-muse-unaligned-vector-move';

%% acados (NLP with the full nonlinear model, Sec. 5.1)
acados.name      = 'furuta_rti';    % OCP name (MEX and folder acados/generated/<name>)
acados.label     = 'acados RTI';    % name in tables and figures
acados.type      = 'SQP_RTI';       % typical real-time use: 1 SQP iteration (1 QP) per sample
acados.max_iter  = 5;      % SQP iterations when type = 'SQP' (= l_max, like mpc_acados.c)
acados.nsub      = 1;      % RK4 substeps per stage (gera.py --nsub 1 for N40)
acados.lm        = 1;      % Levenberg-Marquardt in RTI. Sweep (4 seeds, 15 s): 10 -> capture
                           % 3.3 s and 86% upright; 1 -> 1.8 s and 94%; 0.1 -> 2.3 s, 95% (slower)
acados.lm_sqp    = 10;     % in the 5-iteration SQP (with 1 the HPIPM QP fails, compara.py)
acados.tol       = 1e-6;
acados.qp_solver = 'PARTIAL_CONDENSING_HPIPM';
acados.cond_N    = 20;     % HPIPM partial condensing ([] = N, no condensing). Sweep:
                           % 20 -> 0.63 ms; N -> 0.80; 10 -> 1.16; 5 -> 0.69 ms but 85% upright.
                           % FULL_CONDENSING_HPIPM: the QP fails (MINSTEP) at every sample
acados.hpipm_mode = 'BALANCE';   % SPEED: 68% upright
acados.qp_warm   = 0;      % HPIPM warm start (0: no; 1: primal; 2: primal-dual)
acados.qp_iter_max = 200;  % 50 was not enough with N = 40 (QP_FAILURE)

%% Experiment (sim.c / controlador.c with ensaio.embarcado = 1)
scenario.duration    = 15;                % [s]
scenario.theta1_ref  = 0;
scenario.t_step      = 7.5;               % 45 degree step of the theta1 reference at half time
scenario.theta1_step = 45*pi/180;
scenario.side        = -1;                % swing-up through the -pi side (mirror of +pi)
scenario.kick_a      = 15;                % initial open-loop kick [rad/s^2]: +a, then -a
scenario.kick_ms     = 300;               % total kick duration [ms]
scenario.delay_comp  = 0.02;              % predicts the state 20 ms ahead (1-period delay)
scenario.estimator   = true;              % dtheta2 estimated with the model and the applied theta1''
scenario.est_L1 = 0.5;  scenario.est_L2 = 20;
scenario.dist_t = Inf; scenario.dist_u = 0; scenario.dist_dur = 0;   % torque disturbance (off)

%% Simulated plant (comum/planta.c; compara.py PLANTA = "planta simples")
plant.x0        = [0; pi; 0; 0];      % at rest, hanging down
plant.pert_th2  = 0.1;                % seed > 0: theta2(0) += pert*(U(0,1) - 0.5)
plant.mu2       = 1.2e-4;             % plant viscous friction (fitted on the real runs)
plant.tc2       = 0;                  % pendulum dry friction [N m] (real: ~2e-4..5e-4)
plant.period_delay = true;            % command of sample k acts on [k+1, k+2] (like the ESP32)
plant.a_max     = 300;                % saturation of the 1 kHz firmware loop [rad/s^2]
plant.v_max     = 25;                 % [rad/s]
plant.arm_limit = 1.56;               % software limit of the arm (brakes before it) [rad]
plant.obs_hz    = 40;                 % dtheta2 from the firmware observer [Hz] (0 = ideal)
plant.enc_bits  = 0;                  % AS5600 quantisation (12 on the hardware; 0 = ideal)
plant.steps_rev = 0;                  % theta1 in microsteps (3200 on the hardware; 0 = ideal)

cfg.phys = phys; cfg.mpc = mpc; cfg.chronos = chronos; cfg.acados = acados;
cfg.build = build; cfg.scenario = scenario; cfg.plant = plant;
end
