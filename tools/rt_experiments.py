#!/usr/bin/env python3
"""rt_data experiments and schedulability analysis (SOTR 26/27, Checkpoint 3).

Talks to the board over its UART and records STATUS + TIMING replies.

  throughput  section 14: UART line time, f_max, measured sent rate and loss
  load        section 12: LOAD x RATE grid -> CSV
  buffers     section 10: loss/latency grid for one queue configuration
  rta         section 15: response-time analysis from a LOAD,0 (isolation) run

Use the nRF Connect toolchain python, which ships pyserial, e.g.
  python3 tools/rt_experiments.py load --port /dev/ttyACM0 --csv load.csv
  python3 tools/rt_experiments.py rta --csv load.csv

TIMING values are in microseconds, measured with k_cycle_get_32
(RTC1, 32768 Hz, one tick = 30.5 us).
"""
import argparse
import csv
import math
import os
import re
import sys
import time

TICK_US = 1e6 / 32768

D_RE = re.compile(r"^D,(\d+),(\d+),(-?\d+),(-?\d+),(\d+),(\d+)$")
E_RE = re.compile(r"^E,(RAW_OVERFLOW|FILTERED_OVERFLOW),(\d+)$")
ST_RE = re.compile(r"^STATUS,(\d+),(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)$")
T_RE = re.compile(r"^TIMING,([A-Z]+),(.*)$")
ST_KEYS = ("period", "tx", "raw_ovf", "fil_ovf", "taken", "sent", "load")
EXEC = ("SAMPLE", "FILTER", "TX")
TIMED = EXEC + ("JITTER", "RELEASE", "LATENCY", "CMD")
TIMING_ORDER = TIMED + ("QUEUE", "LOST")

# LOAD levels as in rt_data/src/load.c: (priority, C us, T us)
LOAD_TASKS = {
    1: ("load L1", 7, 2000, 100100),
    2: ("load L2", 4, 2000, 50100),
    3: ("load L3", 4, 20000, 25050),
    4: ("load L4", 1, 20000, 25050),
}
PRIO = {"sampling": 2, "command": 3, "event": 3, "filter": 5, "tx": 6}


def line_chars(line):
    """Characters on the wire: the console sends \\r\\n for every \\n."""
    return len(line) + 2


# --------------------------------------------------------------- board I/O
class Board:
    def __init__(self, port, baud):
        import serial  # pyserial

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.buf = b""
        self.log = []  # (host time, line)

    def _pump(self):
        self.buf += self.ser.read(4096)
        out = []
        while b"\n" in self.buf:
            raw, self.buf = self.buf.split(b"\n", 1)
            line = raw.decode(errors="replace").rstrip("\r")
            self.log.append((time.time(), line))
            out.append(line)
        return out

    def collect(self, secs):
        lines, end = [], time.time() + secs
        while time.time() < end:
            lines += self._pump()
        return lines

    def collect_polling(self, secs, every):
        """collect() that also sends STATUS every `every` s, so TIMING,CMD
        gets one response time per command. None in the last 0.5 s: no reply
        may still be pending when measure() sends its own STATUS."""
        lines, start = [], time.time()
        end, nxt = start + secs, start + every
        while time.time() < end:
            if nxt <= end - 0.5 and time.time() >= nxt:
                self.ser.write(b"STATUS\n")
                nxt += every
            lines += self._pump()
        return lines

    def cmd(self, text, regex=r"^(ACK|ERR),", timeout=3.0):
        self.ser.write((text + "\n").encode())
        rx, end, seen = re.compile(regex), time.time() + timeout, []
        while time.time() < end:
            for line in self._pump():
                seen.append(line)
                m = rx.match(line)
                if m:
                    if line.startswith("ERR"):
                        raise RuntimeError(f"{text}: {line}")
                    return m, seen
        raise TimeoutError(f"no reply to {text!r}; last lines {seen[-5:]}")

    def status(self):
        m, seen = self.cmd("STATUS", ST_RE.pattern)
        return dict(zip(ST_KEYS, map(int, m.groups()))), seen

    def timing(self, timeout=3.0):
        """Returns ({name: [ints]}, chars of the TIMING reply, other lines)."""
        self.ser.write(b"TIMING\n")
        got, chars, other, end = {}, 0, [], time.time() + timeout
        while len(got) < len(TIMING_ORDER) and time.time() < end:
            for line in self._pump():
                m = T_RE.match(line)
                if m:
                    got[m.group(1)] = [int(x) for x in m.group(2).split(",")]
                    chars += line_chars(line)
                else:
                    other.append(line)
        missing = [n for n in TIMING_ORDER if n not in got]
        if missing:
            raise TimeoutError(f"TIMING incomplete, missing {missing}")
        return got, chars, other

    def sync(self):
        """Stop transmission and load, drain what is still in flight."""
        self.cmd("STOP")
        self.cmd("LOAD,0")
        self.collect(0.5)


def measure(b, secs, settle, cmd_every=0.0):
    """RESET_STATS -> wait -> STATUS -> TIMING. STATUS goes first: its reply
    is short, while the ~25 ms TIMING reply delays filter/TX and can cause
    overflows of its own, which must not show up in the STATUS counters.
    With cmd_every > 0, STATUS is also sent every cmd_every s while waiting,
    to sample the command response time under load."""
    b.collect(settle)
    b.cmd("RESET_STATS")
    t0 = time.time()
    lines = (b.collect_polling(secs, cmd_every) if cmd_every > 0
             else b.collect(secs))
    st, seen = b.status()
    dt = time.time() - t0
    tm, t_chars, other = b.timing()
    lines += seen + other
    d = [l for l in lines if D_RE.match(l)]
    e = [l for l in lines if E_RE.match(l)]
    row = {"secs": round(dt, 2)}
    row.update(st)
    for n in TIMED:
        keys = ("n", "min", "avg", "max") + (("missed",) if n in EXEC else ())
        for k, v in zip(keys, tm[n]):
            row[f"{n}_{k}"] = v
    row["raw_q_max"], row["filt_q_max"] = tm["QUEUE"]
    (row["lost_raw_ovf"], row["lost_fil_ovf"], row["skipped"],
     row["filter_fill"]) = tm["LOST"]
    row["lost"] = sum(tm["LOST"][:3])
    row["sent_per_s"] = round(st["sent"] / dt, 1)
    row["d_lines"] = len(d)
    row["d_chars_avg"] = round(sum(map(line_chars, d)) / len(d), 1) if d else 0
    row["d_chars_max"] = max(map(line_chars, d)) if d else 0
    row["e_lines"] = len(e)
    row["timing_chars"] = t_chars
    row["uptime_s"] = int(D_RE.match(d[-1]).group(2)) / 1e6 if d else ""
    return row


def save(rows, path):
    if not path or not rows:
        return
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if new:
            w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} rows -> {path}")


def show(rows, cols):
    print("  ".join(f"{c:>12}" for c in cols))
    for r in rows:
        print("  ".join(f"{str(r.get(c, '')):>12}" for c in cols))


def run_grid(b, levels, rates, secs, settle, tx, label="", cmd_every=0.0):
    rows = []
    for level in levels:
        for rate in rates:
            b.sync()
            b.cmd(f"RATE,{rate}")
            b.cmd(f"LOAD,{level}")
            if tx:
                b.cmd("START")
            print(f"LOAD,{level} RATE,{rate} tx={int(tx)}: {secs} s ...",
                  flush=True)
            row = {"label": label, "load_level": level, "rate_ms": rate,
                   "tx_on": int(tx), "cmd_every": cmd_every}
            row.update(measure(b, secs, settle, cmd_every))
            rows.append(row)
    b.sync()
    b.cmd("RATE,100")
    return rows


# ------------------------------------------------------------- subcommands
def cmd_throughput(b, a):
    """Section 14: T_line = 10 N_char / B, f_max = 1 / T_line, then measure.
    printk busy-polls the UART, so TX only sends while it has the CPU: at the
    fastest rates sampling and filtering take CPU from TX and the delivered
    rate drops below the UART limit. The summary therefore reports the
    highest lossless rate and the highest delivered rate, next to the theory
    and 1/avg(TIMING,TX) from the slowest rate (least CPU contention)."""
    rows = run_grid(b, [0], a.rates, a.secs, a.settle, True, a.label,
                    a.cmd_every)
    for r in rows:
        n = r["d_chars_avg"]
        r["t_line_us"] = round(10 * n / a.baud * 1e6) if n else ""
        r["f_max_theory"] = round(a.baud / (10 * n), 1) if n else ""
        r["f_from_tx_avg"] = (round(1e6 / r["TX_avg"], 1)
                              if r["TX_avg"] else "")
    show(rows, ("rate_ms", "taken", "sent", "sent_per_s", "f_max_theory",
                "f_from_tx_avg", "d_chars_avg", "lost", "raw_q_max",
                "filt_q_max", "uptime_s"))
    slowest = max(rows, key=lambda r: r["rate_ms"])
    print(f"\nUART limit: theory {slowest['f_max_theory']} lines/s for "
          f"{slowest['d_chars_avg']} chars/line, 1/avg TX "
          f"{slowest['f_from_tx_avg']} lines/s (RATE,{slowest['rate_ms']})")
    lossless = [r for r in rows if r["lost"] == 0]
    if lossless:
        best = max(lossless, key=lambda r: r["sent_per_s"])
        print(f"highest lossless rate: RATE,{best['rate_ms']} = "
              f"{best['sent_per_s']} lines/s")
    else:
        print("highest lossless rate: none of the tested rates")
    top = max(rows, key=lambda r: r["sent_per_s"])
    print(f"highest delivered rate: {top['sent_per_s']} lines/s "
          f"(RATE,{top['rate_ms']}, lost {top['lost']})")
    save(rows, a.csv)


def cmd_load(b, a):
    rows = run_grid(b, a.levels, a.rates, a.secs, a.settle, not a.no_tx,
                    a.label, a.cmd_every)
    show(rows, ("load_level", "rate_ms", "SAMPLE_missed", "skipped", "lost",
                "JITTER_min", "JITTER_max", "RELEASE_avg", "RELEASE_max",
                "LATENCY_max", "CMD_max", "raw_q_max", "filt_q_max"))
    save(rows, a.csv)


def cmd_buffers(b, a):
    rows = run_grid(b, a.levels, a.rates, a.secs, a.settle, True, a.label,
                    a.cmd_every)
    show(rows, ("label", "load_level", "rate_ms", "lost", "lost_raw_ovf",
                "lost_fil_ovf", "LATENCY_avg", "LATENCY_max", "raw_q_max",
                "filt_q_max"))
    save(rows, a.csv)


# --------------------------------------------------------------------- RTA
def isolation_costs(a):
    """C from the LOAD,0 rows: max measured + 1 tick (both stamps are rounded
    down to a tick, so the true duration can be up to one tick longer)."""
    c = {"SAMPLE": a.c_sample, "FILTER": a.c_filter, "TX": a.c_tx}
    d_chars, t_chars = 0, 0
    if a.csv:
        with open(a.csv) as f:
            rows = [r for r in csv.DictReader(f) if r["load_level"] == "0"]
        if not rows:
            sys.exit(f"{a.csv}: no LOAD,0 rows")
        for n in c:
            if c[n] is None:
                c[n] = max(float(r[f"{n}_max"]) for r in rows) + TICK_US
        d_chars = max(int(r["d_chars_max"]) for r in rows)
        t_chars = max(int(r["timing_chars"]) for r in rows)
    if None in c.values():
        sys.exit("give --csv with a LOAD,0 run or all of --c-sample/--c-filter/--c-tx")
    if a.reply_chars is not None:
        return c, d_chars, a.reply_chars
    return c, d_chars, t_chars or a.timing_chars


def response_time(task, tasks):
    """R = C + B + sum over hp(i) of ceil(R/Tj) Cj; equal priority counts."""
    hp = [t for t in tasks if t is not task and t["prio"] <= task["prio"]]
    r = task["C"] + task["B"]
    limit = 100 * max(task["T"], 1)
    while True:
        nxt = task["C"] + task["B"] + sum(
            math.ceil(r / t["T"] - 1e-9) * t["C"] for t in hp)
        if abs(nxt - r) < 1e-6:
            return r
        if nxt > limit:
            return math.inf
        r = nxt


def blocking(task, tasks):
    """Priority inheritance, push-through included: a mutex blocks task i if a
    task of priority >= i uses it and a lower-priority task uses it; B_i is the
    sum over those mutexes of the longest lower-priority critical section."""
    b = 0.0
    for m in {m for t in tasks for m in t["cs"]}:
        users = [t for t in tasks if m in t["cs"]]
        lower = [t["cs"][m] for t in users if t["prio"] > task["prio"]]
        if lower and any(t["prio"] <= task["prio"] for t in users):
            b += max(lower)
    return b


def cmd_rta(a):
    c, d_chars, t_chars = isolation_costs(a)
    char_us = 10e6 / a.baud
    e_raw = line_chars("E,RAW_OVERFLOW," + "9" * a.e_digits) * char_us
    e_fil = line_chars("E,FILTERED_OVERFLOW," + "9" * a.e_digits) * char_us
    c_cmd = a.c_cmd_parse + t_chars * char_us
    tx_cs = max(c["TX"], d_chars * char_us)
    print("Assumptions: ISRs ignored; C = LOAD,0 max + 1 tick; command is "
          f"sporadic, min gap {a.cmd_gap} ms, longest reply "
          f"{'given' if a.reply_chars is not None else 'TIMING'} "
          f"({t_chars} chars) + {a.c_cmd_parse} us parsing; event thread "
          f"prints both E lines every {a.event_gap} ms at worst.")
    print(f"C sample {c['SAMPLE']:.0f} us, filter {c['FILTER']:.0f} us, "
          f"tx {c['TX']:.0f} us, command {c_cmd:.0f} us, "
          f"event {e_raw + e_fil:.0f} us\n")
    out = []
    for level in a.levels:
        for rate in a.rates:
            ts = rate * 1000.0
            tasks = [
                {"name": "sampling", "prio": PRIO["sampling"], "C": c["SAMPLE"],
                 "T": ts, "D": ts, "cs": {"stats": a.stats_cs}},
                {"name": "command", "prio": PRIO["command"], "C": c_cmd,
                 "T": a.cmd_gap * 1000.0, "D": None,
                 "cs": {"comMU": c_cmd, "stats": a.stats_cs}},
                {"name": "filter", "prio": PRIO["filter"], "C": c["FILTER"],
                 "T": ts, "D": ts, "cs": {"stats": a.stats_cs}},
                {"name": "tx", "prio": PRIO["tx"], "C": c["TX"], "T": ts,
                 "D": ts, "cs": {"comMU": tx_cs, "stats": a.stats_cs}},
                {"name": "event", "prio": PRIO["event"], "C": e_raw + e_fil,
                 "T": a.event_gap * 1000.0, "D": None,
                 "cs": {"comMU": max(e_raw, e_fil)}},
            ]
            if level in LOAD_TASKS:
                name, prio, cl, tl = LOAD_TASKS[level]
                tasks.append({"name": name, "prio": prio, "C": float(cl),
                              "T": float(tl), "D": float(tl), "cs": {}})
            u = sum(t["C"] / t["T"] for t in tasks)
            print(f"LOAD,{level} RATE,{rate}: U = {u:.3f}")
            print(f"  {'task':10} {'prio':>4} {'C ms':>8} {'T ms':>9} "
                  f"{'B ms':>7} {'R ms':>9} {'D ms':>8}  ok")
            for t in sorted(tasks, key=lambda t: t["prio"]):
                t["B"] = blocking(t, tasks)
                r = response_time(t, tasks)
                ok = "-" if t["D"] is None else ("yes" if r <= t["D"] else "NO")
                d = "-" if t["D"] is None else f"{t['D'] / 1000:.2f}"
                print(f"  {t['name']:10} {t['prio']:>4} {t['C'] / 1000:>8.3f} "
                      f"{t['T'] / 1000:>9.2f} {t['B'] / 1000:>7.3f} "
                      f"{r / 1000:>9.3f} {d:>8}  {ok}")
                out.append({"load_level": level, "rate_ms": rate,
                            "task": t["name"], "prio": t["prio"],
                            "C_us": round(t["C"], 1), "T_us": t["T"],
                            "B_us": round(t["B"], 1),
                            "R_us": round(r, 1) if r != math.inf else "inf",
                            "D_us": t["D"] if t["D"] else "",
                            "schedulable": ok, "U": round(u, 4)})
            print()
    save(out, a.out)


# -------------------------------------------------------------------- main
def ints(s):
    return [int(x) for x in s.split(",")]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="what", required=True)

    def board_args(sp, levels, rates, secs, cmd_every):
        sp.add_argument("--port", default="/dev/ttyACM0")
        sp.add_argument("--baud", type=int, default=115200)
        sp.add_argument("--levels", type=ints, default=levels)
        sp.add_argument("--rates", type=ints, default=rates,
                        help="sampling periods in ms, comma separated")
        sp.add_argument("--secs", type=float, default=secs,
                        help="measurement time per run")
        sp.add_argument("--settle", type=float, default=1.0)
        sp.add_argument("--label", default="")
        sp.add_argument("--csv", help="append rows to this CSV")
        sp.add_argument("--cmd-every", type=float, default=cmd_every,
                        help="send STATUS every this many s during a run "
                        "to sample the command response time; 0 = off")

    board_args(sub.add_parser("throughput", help="section 14"), [0],
               [5, 4, 3, 2, 1], 10, 0.0)
    sp = sub.add_parser("load", help="section 12")
    # >= 30 s: the off-grid load period sweeps every alignment
    board_args(sp, [0, 1, 2, 3, 4], [100, 20, 10], 30, 1.0)
    sp.add_argument("--no-tx", action="store_true")
    board_args(sub.add_parser("buffers", help="section 10, run once per "
                              "queue configuration with --label"),
               [0, 3], [10, 5, 2], 30, 1.0)

    sp = sub.add_parser("rta", help="section 15")
    sp.add_argument("--csv", help="CSV from 'load' with LOAD,0 rows")
    sp.add_argument("--c-sample", type=float, help="override C, us")
    sp.add_argument("--c-filter", type=float, help="override C, us")
    sp.add_argument("--c-tx", type=float, help="override C, us")
    sp.add_argument("--c-cmd-parse", type=float, default=100.0,
                    help="command parsing time, us (assumed)")
    sp.add_argument("--timing-chars", type=int, default=290,
                    help="TIMING reply length if not in the CSV")
    sp.add_argument("--reply-chars", type=int,
                    help="longest command reply on the wire, chars; "
                    "overrides the TIMING length (e.g. a STATUS reply, "
                    "to model operation without TIMING)")
    sp.add_argument("--cmd-gap", type=float, default=1000.0,
                    help="minimum time between commands, ms")
    sp.add_argument("--event-gap", type=float, default=500.0)
    sp.add_argument("--e-digits", type=int, default=5,
                    help="digits of the overflow total in an E line")
    sp.add_argument("--stats-cs", type=float, default=TICK_US,
                    help="stats mutex critical section, us")
    sp.add_argument("--baud", type=int, default=115200)
    sp.add_argument("--levels", type=ints, default=[0, 1, 2, 3, 4])
    sp.add_argument("--rates", type=ints, default=[100, 20, 10])
    sp.add_argument("--out", help="write the RTA table to this CSV")

    a = p.parse_args()
    if a.what == "rta":
        cmd_rta(a)
        return
    b = Board(a.port, a.baud)
    b.sync()
    {"throughput": cmd_throughput, "load": cmd_load,
     "buffers": cmd_buffers}[a.what](b, a)


if __name__ == "__main__":
    main()
