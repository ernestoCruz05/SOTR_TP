# Board results

nRF52840 DK (PCA10056), UART 115200 baud, measured on 2026-12-17/18 with
`tools/rt_experiments.py`. Times are in µs, measured with `k_cycle_get_32`
(32768 Hz, 30.5 µs resolution).

| File | PDF section | Content |
|---|---|---|
| `throughput.csv` | §14 | LOAD,0 at RATE 5..1 ms: sent rate, line length, theoretical f_max, losses |
| `load.csv` | §12, §13 | LOAD 0–4 × RATE 100/20/10 ms, 30 s each: execution times, jitter, release delay, latency, command response time, missed deadlines, queue occupancy, losses |
| `buffers.csv` | §10 | queues 4/8, 16/32 and 32/64 at LOAD 0 and 3 × RATE 10/5/2 ms: losses and latency |
| `rta_timing.*` | §15 | response-time analysis from the LOAD,0 rows; longest command reply = TIMING (254 chars) |
| `rta_help.*` | §15 | same, longest reply = HELP (108 chars) |
| `rta_status.*` | §15 | same, longest reply = STATUS (32 chars) |
| `board_checks/c1..c7.log` | §12, CP3 demo | raw serial logs: boot, idle, LOAD,4 at 100 and 10 ms, queue backlog with E lines, RESET_STATS during overflow, demo rehearsal |

`load` and `buffers` send STATUS every 1 s during each run to sample the
command response time (`cmd_every` column); `throughput` does not.
