#!/usr/bin/env python3
"""Run on the real pendulum with the controller on the PC (furuta -ext), through the TCP bridge of TraceView, saved as .mat.

    python pc/ensaio_ext.py chronos [--duracao 10] [--nome test] [secao.chave=valor ...]
    python pc/ensaio_ext.py acados  [--duracao 10] [--nome test] [secao.chave=valor ...]

Before: TraceView with the bridge on (Settings > Connections > Scripts), furuta connected over the Serial link,
a light panel (drawing the plots delays the samples) and the pendulum still, hanging.
Does furuta -home, waits for READY (the driver switches off 10 s later), runs pc/ext_ctl(.exe | _acados_N<Np>.exe) and saves
runs/<date>_<time>_ext_<solver>[_nome].mat with the columns of the ext_ctl CSV (vectors), its output and the log.
The secao.chave=valor pairs go to ext_ctl (on top of furuta.ini and of what the board sends), not to the board.
"""
import argparse, csv, datetime, json, os, re, socket, subprocess, sys, time

import numpy as np
from scipy.io import savemat

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)


def pede(texto, espera_ms=600, porta=5170):
    s = socket.create_connection(("127.0.0.1", porta), timeout=15)
    f = s.makefile("rb")
    f.readline()   # hello
    s.sendall((json.dumps({"id": 1, "op": "command", "device": "furuta", "text": texto, "wait_ms": espera_ms}) + "\n").encode())
    while True:
        r = json.loads(f.readline())
        if r.get("id") == 1:
            s.close()
            return re.sub(r"\x1b\[[0-9;]*m", "", r.get("output") or r.get("error") or "").replace("\r", "")


def temperatura(porta=5170):
    """Driver temperature [°C] (temperatura topic, driver field; NaN if nothing arrives)."""
    try:
        s = socket.create_connection(("127.0.0.1", porta), timeout=5)
        f = s.makefile("rb")
        f.readline()
        s.sendall(b'{"id":1,"op":"subscribe","device":"furuta","topic":"temperatura","rate":2}\n')
        fim = time.time() + 4
        while time.time() < fim:
            m = json.loads(f.readline())
            if m.get("topic") == "temperatura":
                s.close()
                return float(m["v"]["driver"])
    except Exception:
        pass
    return float("nan")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("solver", choices=["chronos", "acados"])
    ap.add_argument("--duracao", type=float, default=None, help="ensaio.duracao on the board [s] (ini -set)")
    ap.add_argument("--nome", default="")
    ap.add_argument("--sem-home", action="store_true", help="the board is already in READY")
    ap.add_argument("pares", nargs="*", help="secao.chave=valor for ext_ctl")
    a = ap.parse_intermixed_args()

    temp_ini = temperatura()   # before the homing: READY lasts only 10 s (the driver switches off)
    if a.duracao is not None:
        # ini -reset first: the board keeps every ini -set of the session for -ext_cfg, and one per run overflows the list
        pede("ini -reset")
        print(pede(f"ini -set ensaio.duracao={a.duracao:g}").strip().splitlines()[0])
    if not a.sem_home:
        print(pede("furuta -home").strip().splitlines()[0])
        for _ in range(60):
            time.sleep(0.5)
            if "loop READY" in pede("furuta -status", 300):
                break
        else:
            sys.exit("the homing did not reach READY (see the board log)")
        print("READY")

    agora = datetime.datetime.now()
    base = f"{agora:%Y-%m-%d_%H%M}_ext_{a.solver}" + (f"_{a.nome}" if a.nome else "")
    csv_path = os.path.join(AQUI, base + ".csv")
    np_ = next((p.split("=")[1] for p in a.pares if p.startswith("mpc.Np=")), "6")
    exe = os.path.join(AQUI, ("ext_ctl_acados.exe" if np_ == "6" else f"ext_ctl_acados_N{np_}.exe") if a.solver == "acados" else "ext_ctl.exe")
    cmd = [exe, os.path.join(AQUI, "..", "common", "furuta.ini"), csv_path, f"mpc.solver={a.solver}", *a.pares]
    print("running:", " ".join(os.path.basename(c) for c in cmd))
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", cwd=AQUI, timeout=600)
    saida = p.stdout + p.stderr
    resumo = [l for l in saida.splitlines() if re.match(r"(start|end|\d+ samples|ext_cfg|the firmware|furuta -)", l)]
    print("\n".join(resumo))
    if not os.path.exists(csv_path):
        sys.exit("no CSV: the run did not start")

    with open(csv_path, newline="") as f:   # a cut last line (ext_ctl killed midway) is left out
        linhas = [r for r in csv.DictReader(f) if None not in r.values() and "" not in r.values()]
    if not linhas:
        sys.exit("empty CSV: the run did not start")
    dados = {k: np.array([float(r[k]) for r in linhas]) for k in linhas[0]}
    time.sleep(0.5)   # the firmware summary comes out at the end of the run
    log = pede("furuta -status", 300)
    temp_fim = temperatura()
    mat = dict(dados)
    mat.update(solver=a.solver, data=agora.isoformat(timespec="seconds"), pares=" ".join(a.pares),
               temp_driver_ini=temp_ini, temp_driver_fim=temp_fim,
               duracao=a.duracao if a.duracao is not None else np.nan, saida_ext_ctl=saida, status_placa=log,
               colunas=list(linhas[0].keys()))
    os.makedirs(os.path.join(RAIZ, "runs"), exist_ok=True)
    mat_path = os.path.join(RAIZ, "runs", base + ".mat")
    savemat(mat_path, mat, do_compression=True)
    os.remove(csv_path)
    th2 = dados["theta2_ctl"]
    topo = np.mean(np.abs(th2) < 0.15) * 100
    print(f"saved {os.path.relpath(mat_path, RAIZ)}: {len(linhas)} samples, {topo:.0f}% with |θ2| < 0.15 rad, "
          f"mean delay {np.nanmean(dados['atraso_ms'][1:]):.2f} ms (max {np.nanmax(dados['atraso_ms'][1:]):.2f}), "
          f"driver {temp_ini:.1f} -> {temp_fim:.1f} °C")


if __name__ == "__main__":
    main()
