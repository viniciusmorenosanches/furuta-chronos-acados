"""Generates the C code of the Furuta NMPC in acados (full nonlinear model), to compare with the qLPV NMPC + CHRONOS.

    python common/acados/gera.py [--N 6] [--nsub 4] [--qp PARTIAL_CONDENSING_HPIPM]
    python common/acados/gera.py --N 40 --nsub 1 --saida common/acados/generated_N40

Output in common/acados/generated/ (compiled by pc/Makefile and by the firmware). Only the STRUCTURE of the problem
is in the generated code (N, dimensions, which constraints exist, RK4 substeps). The values (physical parameters,
step of each stage, weights, bounds, reference) are set at run time by common/mpc_acados.c from
mpc_config, the same numbers CHRONOS receives.

Same problem as CHRONOS (common/chronos.h, common/qlpv_mpc.c), with the nonlinear dynamics in place of the qLPV:
  state        x = (θ1, θ2, dθ1, dθ2, u_ant): u_ant is the u of the previous stage, for the cost and the Δu bound
  input        u (torque on the virtual arm)
  dynamics     discrete: RK4 with nsub substeps of the ODE of modelo_ode (Euler-Lagrange, no dry friction) over the
               step h_k of the stage (p[7]); u_ant+ = u
  cost         ½‖x_k − ref‖²_{W_k} (k = 1..N, stage weight Q, as in CHRONOS), ½·Rdu·(u_k − u_ant_k)² (k = 0..N-1),
               terminal ½‖x_N − ref‖²_{2P} (DLQR); automatic scaling by the step switched off (mpc_config gives the weight)
  constraints  u and Δu hard; θ1, dθ1, dθ2 soft with an L1 slack (stages 1..N)
"""
import argparse
import os
import shutil
import sys

import casadi as ca
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.normpath(os.path.join(AQUI, "..", ".."))
os.environ.setdefault("ACADOS_SOURCE_DIR", os.path.join(RAIZ, "..", "external", "acados"))

from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver  # noqa: E402

NOME = "furuta"
NP = 10  # alpha, beta, gamma, delta, eta, mu1, mu2, h, alpha_r, mu1_r (real arm: motor torque)
ITER_MAX = 20   # maximum SQP iterations (mpc.l_max <= this)


def ode(x, u, p):
    """modelo_ode (common/modelo.c) with tc2 = 0."""
    al, be, ga, de, et, mu1, mu2 = (p[i] for i in range(7))
    th2, d1, d2 = x[1], x[2], x[3]
    s, c, s2 = ca.sin(th2), ca.cos(th2), ca.sin(2 * th2)
    M11, M12, M22 = al + be * s * s, ga * c, de
    N11, N12, N21 = be * d2 * s2, -ga * d2 * s, -0.5 * be * d1 * s2
    r1 = u - mu1 * d1 - (N11 * d1 + N12 * d2)
    r2 = -mu2 * d2 - N21 * d1 + et * s
    det = M11 * M22 - M12 * M12
    return ca.vertcat(d1, d2, (M22 * r1 - M12 * r2) / det, (-M12 * r1 + M11 * r2) / det)


def torque(x, u, p):
    """Motor τ (modelo_saidas, common/modelo.c, without the velocity saturation of the qLPV): 1st row of the model with
    the REAL arm (alpha_r, mu1_r) and the θ̈1 the virtual model gives for u, θ̈2 from the 2nd row."""
    al, be, ga, de, et, mu1, mu2 = (p[i] for i in range(7))
    al_r, mu1_r = p[8], p[9]
    th2, d1, d2 = x[1], x[2], x[3]
    s, c, s2 = ca.sin(th2), ca.cos(th2), ca.sin(2 * th2)
    a = ode(x, u, p)[2]
    dd2 = (-mu2 * d2 + 0.5 * be * d1 * d1 * s2 + et * s - ga * c * a) / de
    return (al_r + be * s * s) * a + ga * c * dd2 + mu1_r * d1 + be * s2 * d1 * d2 - ga * s * d2 * d2


def modelo(nsub):
    x = ca.SX.sym("x", 5)
    u = ca.SX.sym("u", 1)
    p = ca.SX.sym("p", NP)
    h = p[7] / nsub
    xs = x[:4]
    for _ in range(nsub):   # RK4, u constant over the stage (as modelo_passo)
        k1 = ode(xs, u, p)
        k2 = ode(xs + h / 2 * k1, u, p)
        k3 = ode(xs + h / 2 * k2, u, p)
        k4 = ode(xs + h * k3, u, p)
        xs = xs + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    m = AcadosModel()
    m.name = NOME
    m.x, m.u, m.p = x, u, p
    m.disc_dyn_expr = ca.vertcat(xs, u)
    # at the start of the stage: commanded θ̈1 (modelo_acel_braco) and motor τ (modelo_saidas), for |θ̈1| <= a_max and
    # |τ| <= tau_max (CHRONOS linearised as C(ρ)x + D(ρ)u, redone at each ρ iteration; here the exact expression)
    m.con_h_expr_0 = m.con_h_expr = ca.vertcat(ode(x[:4], u, p)[2], torque(x[:4], u, p))
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--N", type=int, default=6, help="stages (= mpc.Np)")
    ap.add_argument("--nsub", type=int, default=4, help="RK4 substeps per stage")
    ap.add_argument("--qp", default="PARTIAL_CONDENSING_HPIPM",
                    help="PARTIAL_CONDENSING_HPIPM | FULL_CONDENSING_HPIPM")
    ap.add_argument("--saida", default=os.path.join(AQUI, "generated"), help="output folder")
    a = ap.parse_args()
    N = a.N

    ocp = AcadosOcp()
    ocp.name = NOME
    ocp.model = modelo(a.nsub)
    # reference values for the generation only (mpc_acados.c overwrites all of them)
    ocp.parameter_values = np.array([5.5e-3, 1.6e-4, 1.2e-4, 1.8e-4, 1.5e-2, 1e-3, 1.4e-4, 0.02, 5e-4, 0])

    so = ocp.solver_options
    so.N_horizon = N
    so.tf = 0.02 * N
    so.integrator_type = "DISCRETE"
    so.nlp_solver_type = "SQP"
    so.nlp_solver_max_iter = ITER_MAX   # ceiling (memory of the statistics); mpc_acados.c uses mpc.l_max
    so.hessian_approx = "GAUSS_NEWTON"
    so.qp_solver = a.qp
    so.qp_solver_iter_max = 200   # 50 was not enough with N = 40 (QP_FAILURE); the HPIPM memory is sized from this
    so.cost_scaling = np.ones(N + 1)   # the weight per stage already comes from mpc_config (∝ duration), as in CHRONOS
    so.print_level = 0

    # cost: y = (θ1, θ2, dθ1, dθ2, u − u_ant), y_e = (θ1, θ2, dθ1, dθ2)
    c = ocp.cost
    c.cost_type = c.cost_type_0 = c.cost_type_e = "LINEAR_LS"
    Vx = np.zeros((5, 5))
    Vx[:4, :4] = np.eye(4)
    Vx[4, 4] = -1
    Vu = np.zeros((5, 1))
    Vu[4, 0] = 1
    c.Vx = c.Vx_0 = Vx
    c.Vu = c.Vu_0 = Vu
    c.W = c.W_0 = np.diag([10, 500, 5, 1, 750.0])
    c.yref = c.yref_0 = np.zeros(5)
    c.Vx_e = np.hstack([np.eye(4), np.zeros((4, 1))])
    c.W_e = np.diag([10, 500, 5, 1.0])
    c.yref_e = np.zeros(4)

    k = ocp.constraints
    k.x0 = np.array([0, np.pi, 0, 0, 0.0])
    k.idxbu, k.lbu, k.ubu = np.array([0]), np.array([-2.5]), np.array([2.5])
    k.C = np.array([[0, 0, 0, 0, -1.0]])   # Δu = u − u_ant
    k.D = np.array([[1.0]])
    k.lg, k.ug = np.array([-10.0]), np.array([10.0])
    # |θ̈1| <= a_max (stages 0..N-1); mpc_acados.c sets ±a_max (or ±1e6 with mpc.a_max = 0)
    k.lh_0 = k.lh = np.array([-300.0, -0.41])
    k.uh_0 = k.uh = np.array([300.0, 0.41])
    ib = np.array([0, 2, 3])               # θ1, dθ1, dθ2 (θ2 unbounded: BIG in CHRONOS)
    lb, ub = np.array([-1.46, -25, -25.0]), np.array([1.46, 25, 25.0])
    k.idxbx, k.lbx, k.ubx, k.idxsbx = ib, lb, ub, np.arange(3)
    k.idxbx_e, k.lbx_e, k.ubx_e, k.idxsbx_e = ib, lb, ub, np.arange(3)
    # |θ̈1| <= a_max soft (L1 slack): hard, with x0 fixed and |Δu| hard, sometimes no u fits at stage 0, the QP
    # fails and the arm stays still. Slacks per stage, in the acados order: [θ1, dθ1, dθ2, θ̈1] (1..N-1), [θ̈1] (0),
    # [θ1, dθ1, dθ2] (N); the weights come from mpc_acados.c
    # τ soft as well: [θ1, dθ1, dθ2, θ̈1, τ] (1..N-1), [θ̈1, τ] (0)
    k.idxsh = k.idxsh_0 = np.array([0, 1])
    z = np.array([1e5, 1e3, 1e3])
    c.zl = c.zu = np.r_[z, 1e3, 1e5]
    c.Zl = c.Zu = np.zeros(5)
    c.zl_0 = c.zu_0 = np.array([1e3, 1e5])
    c.Zl_0 = c.Zu_0 = np.zeros(2)
    c.zl_e = c.zu_e = z
    c.Zl_e = c.Zu_e = np.zeros(3)

    if os.path.isdir(a.saida):
        shutil.rmtree(a.saida)
    json = f"{NOME}_ocp.json"   # relative to the output folder
    ocp.code_gen_options.code_export_directory = a.saida
    ocp.code_gen_options.json_file = json
    AcadosOcpSolver.generate(ocp, verbose=False)
    # only what is needed to compile (the rest is the acados example/Makefile/CMake)
    for f in os.listdir(a.saida):
        if f.startswith("main_") or f in ("Makefile", "CMakeLists.txt", "make_sfun.m", "acados_sim_solver_furuta.c",
                                          "acados_sim_solver_furuta.h", "acados_sim_solver.pxd", "acados_solver.pxd"):
            os.remove(os.path.join(a.saida, f))
    os.remove(os.path.join(a.saida, json))
    with open(os.path.join(a.saida, "furuta_gerado.h"), "w", encoding="utf-8") as f:
        f.write(f"/* Generated by common/acados/gera.py: generation options that mpc_acados.c needs to know. */\n"
                f"#define FURUTA_NSUB {a.nsub}   /* RK4 substeps per stage */\n")
    print(f"generated in {a.saida}: N = {N}, nsub = {a.nsub}, QP = {a.qp}")


if __name__ == "__main__":
    sys.exit(main())
