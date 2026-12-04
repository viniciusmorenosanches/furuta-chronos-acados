#!/usr/bin/env python3
"""Bench of the embedded CHRONOS (motor off) through the bridge: furuta -bench for each configuration.

    python experiments/bench_esp32.py [--out experiments/data/bench_<date>.txt]

Configurations: the firmware default (N6, variable step) and the problem of Sec. 5 (N40 uniform) with l_max 1
(warm-start) and 5 (iterative, cut by the time budget). The full bench output is saved for the paper.
"""
import argparse, datetime, json, os, re, socket, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
COMMON = ["mpc.Np=40", "mpc.horizonte=0.8", "mpc.Q=10 100 10 1", "mpc.Rdu=750", "mpc.peso_exp=0",
          "mpc.a_max=300", "mpc.tau_max=0.41"]
CASES = [("firmware default (N6, variable step)", []),
         ("Sec. 5, N40, l_max 1 (warm-start)", COMMON + ["mpc.l_max=1"]),
         ("Sec. 5, N40, l_max 5 (iterative)", COMMON + ["mpc.l_max=5"])]


class Link:
    def __init__(self):
        self.s = socket.create_connection(("127.0.0.1", 5170), timeout=30)
        self.f = self.s.makefile("rb")
        self.f.readline()
        self.i = 0

    def req(self, **m):
        self.i += 1
        m["id"] = self.i
        self.s.sendall((json.dumps(m) + "\n").encode())
        while True:
            r = json.loads(self.f.readline())
            if r.get("id") == self.i:
                return r

    def cmd(self, text, wait_ms=800):
        return self.req(op="command", device="furuta", text=text, wait_ms=wait_ms).get("output", "")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "data", f"bench_{datetime.date.today().isoformat()}.txt"))
    ap.add_argument("--timeout", type=float, default=240, help="max seconds per bench")
    a = ap.parse_args()
    L = Link()
    text = []
    for name, sets in CASES:
        L.cmd("ini -reset")
        for p in sets:
            out = L.cmd(f"ini -set {p}")
            if re.search(r"(?i)\berr", out):
                sys.exit(f"ini -set {p}: {out}")
        n0 = L.req(op="read_terminal", since=10**9)["next"]
        L.cmd("furuta -bench", 3000)
        out, end = "", time.time() + a.timeout
        while time.time() < end:
            time.sleep(1.0)
            out = L.req(op="read_terminal", since=n0)["output"]
            if "bench: memória" in out or "falha ao criar" in out:   # last line of bench.c
                time.sleep(1.0)
                out = L.req(op="read_terminal", since=n0)["output"]
                break
        block = f"===== {name}\n{' ; '.join(sets) or '(furuta.ini)'}\n{out}\n"
        print(block, flush=True)
        text.append(block)
    L.cmd("ini -reset")
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write("\n".join(text))
    print(f"saved {a.out}")


if __name__ == "__main__":
    main()
