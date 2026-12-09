#!/usr/bin/env python3
"""Build the native LF programs, exercise their policies, or regenerate the figures."""
import argparse
from contextlib import nullcontext
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
BIN = ROOT / "build" / "bin"
PROGRAMS = {
    "PalletPickupReExecution": Path("re-execution/PalletPickupReExecution.lf"),
    "PalletPickupTimer": Path("timer/PalletPickupTimer.lf"),
    "PalletPickupRevocation": Path("revocation/PalletPickupRevocation.lf"),
}
TERMINAL = {"write", "denied", "unavailable", "late", "stale", "wrong_pallet", "incomplete_load"}
NS = 1_000_000


@dataclass(frozen=True)
class Case:
    name: str
    program: str
    policy: str
    end: str
    at: int
    query: int = -1
    fault: int = 3
    rtt: int = 4
    lag: int = 0

    @property
    def deadline(self):
        return 32 if self.program == "PalletPickupRevocation" else 42


# at and query are expected logical milliseconds, never targets for the physical trace.
CASES = (
    Case("cached-last", "PalletPickupReExecution", "cached", "stale", 41),
    Case("finish-last", "PalletPickupReExecution", "completion", "late", 45, 41),
    Case("report-last", "PalletPickupReExecution", "report", "write", 41, 31),
    Case("report-first", "PalletPickupReExecution", "report", "write", 41, 11, fault=1),
    Case("report-middle", "PalletPickupReExecution", "report", "write", 41, 21, fault=2),
    Case("finish-boundary", "PalletPickupReExecution", "completion", "write", 42, 41, rtt=1),
    Case("report-boundary", "PalletPickupReExecution", "report", "write", 42, 31, rtt=11),
    Case("timer-healthy", "PalletPickupTimer", "timer", "write", 30, fault=0),
    Case("timer-last12", "PalletPickupTimer", "timer", "write", 42, 30, rtt=12),
    Case("timer-last13", "PalletPickupTimer", "timer", "late", 43, 30, rtt=13),
    Case("fixed-last13", "PalletPickupTimer", "fixed", "write", 41, 6, rtt=13),
    Case("fixed-last35", "PalletPickupTimer", "fixed", "write", 41, 6, rtt=35),
    Case("fixed-healthy", "PalletPickupTimer", "fixed", "write", 30, 6, fault=0, rtt=13),
    Case("timer-healthy-lag4", "PalletPickupTimer", "timer", "write", 34, 30, fault=0, rtt=12, lag=4),
    Case("revoked-cached", "PalletPickupRevocation", "cached", "write", 24, fault=0),
    Case("revoked-recheck", "PalletPickupRevocation", "recheck", "denied", 28, 24, fault=0),
    Case("permitted-cached", "PalletPickupRevocation", "cached", "write", 24, fault=0),
    Case("permitted-recheck", "PalletPickupRevocation", "recheck", "write", 28, 24, fault=0),
    Case("wrong-pallet", "PalletPickupRevocation", "cached", "wrong_pallet", 24, fault=0),
    Case("missing-carton", "PalletPickupRevocation", "cached", "incomplete_load", 24, fault=0),
)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def program_inputs():
    shared = ROOT / "lib"
    return sorted([*(ROOT / path for path in PROGRAMS.values()), *shared.glob("*.lf"), *shared.glob("*.h")])


def build():
    BIN.parent.mkdir(exist_ok=True)
    inputs = program_inputs()
    for app, entry in PROGRAMS.items():
        binary = BIN / app
        if binary.is_file() and binary.stat().st_mtime >= max(p.stat().st_mtime for p in inputs):
            continue
        compiler = shutil.which(os.environ.get("LFC", "lfc"))
        require(compiler is not None, "Set LFC to a native LF 0.13.0 lfc, or put lfc on PATH.")
        command = [compiler]
        if os.environ.get("CC"):
            command.append("--compiler=" + os.environ["CC"])
        print(f"Compiling {app} ...", flush=True)
        subprocess.run(command + ["-o", str(ROOT/"build"), str(ROOT/entry)], check=True, cwd=ROOT)
        require(binary.is_file(), f"lfc did not produce {binary}")


def rows_for(stdout):
    rows = []
    for line in stdout.splitlines():
        if line.startswith("SHIP\t"):
            _, t, actor, event, value = line.split("\t")
            rows.append(dict(time_ns=int(t), actor=actor, event=event, value=int(value)))
    return rows


def verify(case, rows, scale, live, audit, expected, calculated, emitted, deliveries):
    order, pallet, cartons, dock, correct_pallet, complete_load = expected
    def select(name):
        return [r for r in rows if r["event"] == name]
    def one(name):
        found = select(name)
        require(len(found) == 1, f"{case.name}: expected exactly one {name}")
        return found[0]
    terminal = [r for r in rows if r["event"] in TERMINAL]
    require(len(terminal) == 1, f"{case.name}: expected one output decision")
    outcome = terminal[0]
    require(outcome["actor"] == "AccessControl", "Unexpected writer of the pickup command")
    start = one("start")
    setup = one("setup_grant" if live else "initial_grant")
    command = one("command")
    ready = one("pallet_ready")
    require(start["time_ns"] == 0 and ready["actor"] == "PalletizingRobot" and ready["value"] == pallet,
            "Missing pallet identification from Company A")
    require(ready["time_ns"] <= command["time_ns"] <= outcome["time_ns"], "Incorrect event order")
    require(command["value"] == order and calculated == [expected], "Prepared command differs from shipping order checks")
    require([r["value"] for r in select("checkpoint")] == [1,2,3], "Incorrect checkpoint order")
    require([r["value"] for r in select("failure")] == ([case.fault] if case.fault else []),
            "Incorrect number or location of failures")
    written = outcome["event"] == "write"
    require(emitted == deliveries == ([expected] if written else []), "Pickup and delivery disagree with the decision")
    if written:
        require(correct_pallet and complete_load, "Forklift collected an incorrect load")
    previous = outcome
    for name, actor, value in [("pickup_started", "AutonomousForklift", pallet),
                                ("arrived_at_dock", "AutonomousForklift", dock),
                                ("delivery_confirmed", "PalletizingRobot", order)]:
        found = select(name)
        require([(r["actor"], r["value"]) for r in found] == ([(actor, value)] if written else []),
                f"{case.name}: unexpected {name}")
        if written:
            require(rows.index(previous) < rows.index(found[0]) and previous["time_ns"] <= found[0]["time_ns"],
                    "Pickup, arrival or acknowledgement out of order")
            previous = found[0]
    if written and not live:
        require(one("arrived_at_dock")["time_ns"] - one("pickup_started")["time_ns"] == 100*NS,
                "Incorrect illustrative travel interval")
    requests, replies = select("request"), select("reply")
    require(len(requests) == len(replies) <= 1, "Supplemental request/reply mismatch")
    if requests:
        require(requests[0]["time_ns"] <= replies[0]["time_ns"], "Reply preceded send")
    revoked = case.name.startswith("revoked-")
    if revoked:
        require(one("revocation_ack")["time_ns"] <= command["time_ns"], "Revocation must precede command availability in this example")
    else:
        require(not select("revocation_ack"), "Unexpected revocation")
    if outcome["event"] == "write":
        require(outcome["value"] == order and outcome["time_ns"] <= case.deadline * NS * scale,
                "Pickup command was late or carried the wrong order")
        age = one("age_ns")["value"]
        possible_bases = {-setup["value"]}
        if replies and replies[0]["value"] == 1 and replies[0]["time_ns"] <= outcome["time_ns"]:
            possible_bases.add(requests[0]["time_ns"])
        require(0 <= age <= 35 * NS * scale and outcome["time_ns"] - age in possible_bases,
                "Missing a fresh positive decision at output")
    else:
        require(outcome["value"] == 0, "Incorrect suppression record")
    expected_verdict = int(not revoked)
    require(all(r["value"] == expected_verdict for r in replies), "Unexpected permission verdict")
    if live:
        expected = [(0, "CHECK", 1)]
        if revoked:
            expected.append((2, "REVOKE", 1))
        if requests:
            expected.append((1, "CHECK", expected_verdict))
        require(audit == expected, f"{case.name}: authority audit and LF trace disagree")
        if case.name in ("wrong-pallet", "missing-carton"):
            require(outcome["event"] == case.end, "Incorrect pallet or load was accepted")
        if case.policy == "recheck" and revoked:
            require(outcome["event"] == "denied", "Fresh check did not suppress the withdrawn permission")
    else:
        require((outcome["event"], outcome["time_ns"]) == (case.end, case.at*NS), f"{case.name}: unexpected outcome")
        require([r["time_ns"] for r in requests] == ([case.query*NS] if case.query >= 0 else []),
                f"{case.name}: incorrect query time/count")
        if requests:
            require(replies[0]["time_ns"] == (case.query+case.rtt)*NS, "Incorrect modeled exchange duration")
    return outcome, len(requests)


def save_csv(path, fields, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_suite(args):
    selected = [c for c in CASES if not args.case or c.name in args.case]
    live = args.mode == "live"
    scale = args.scale if live else 1
    require(0 < args.order_id < 2**31, "Use a positive 32-bit work order ID.")
    require(all(0 < v < 2**31-1 for v in (args.pallet, args.cartons, args.dock)),
            "Use positive pallet, carton and dock numbers below 2147483647.")
    require(1 <= scale <= 100, "Select a time scale between 1 and 100.")
    out = args.out
    stamp = datetime.now(timezone.utc)
    if out is None:
        out = ROOT/"runs"/(args.mode+"-"+stamp.strftime("%Y%m%dT%H%M%S%fZ"))
    out = out.resolve()
    require(not out.exists(), f"Use a new output directory: {out}")
    build()
    context = nullcontext(None)
    if live:
        from scripts.live_fixture import open_fixture
        context = open_fixture(args.experiments.resolve())
    summary = []
    out.mkdir(parents=True)
    fingerprint = {str(p.relative_to(ROOT)): sha(p) for p in program_inputs()}
    fingerprint.update({p: sha(ROOT/p) for p in ("run.py", "scripts/live_fixture.py")})
    manifest = dict(mode=args.mode, clock="job-relative monotonic" if live else "LF logical",
                    time_scale=scale, order_id=args.order_id, expected_pallet=args.pallet, expected_cartons=args.cartons, shipping_dock=args.dock, os=platform.system(), machine=platform.machine(), python=platform.python_version(),
                    started_utc=stamp.isoformat(), source_sha256=fingerprint, complete=False,
                    cases=[c.name for c in selected])
    def manifest_write():
        (out/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    manifest_write()
    with context as fixture:
        if live:
            manifest["sst_auth_jar_sha256"] = fixture.jar_sha256
        print("case                       outcome      time (ms)   extra checks")
        for job, case in enumerate(selected, start=1):
            revoked = case.name.startswith("revoked-")
            if live:
                fixture.begin(job, revoked)
            scanned = args.pallet + int(case.name == "wrong-pallet")
            loaded = args.cartons - int(case.name == "missing-carton")
            env = dict(os.environ, SHIP_ORDER=str(args.order_id), SHIP_PALLET=str(args.pallet), SHIP_DOCK=str(args.dock),
                       SHIP_SCANNED=str(scanned), SHIP_CARTONS=str(args.cartons), SHIP_LOADED=str(loaded),
                       SHIP_POLICY=case.policy, SHIP_FAULT=str(case.fault), SHIP_RTT=str(case.rtt),
                       SHIP_LAG=str(case.lag), SHIP_SCALE=str(scale), SHIP_JOB=str(job), SHIP_REVOKE=str(int(revoked)),
                       SHIP_PORT=str(fixture.port if live else 0))
            proc = subprocess.run([str(BIN/case.program)], cwd=ROOT, env=env, text=True, capture_output=True,
                                  timeout=max(12, scale*.2+6))
            require(proc.returncode == 0, f"{case.name}: LF process failed: {proc.stderr.strip()[-350:]}")
            rows = rows_for(proc.stdout)
            save_csv(out/(case.name+".csv"), ["time_ns","actor","event","value"], rows)
            audit = [tuple(r[1:]) for r in fixture.requests if r[0] == job] if live else []
            require(not live or fixture.error is None, "SST adapter reported an error")
            def records(label):
                return [tuple(int(x) for x in s.split("\t")[1:])
                        for s in proc.stdout.splitlines() if s.startswith(label+"\t")]
            expected = (args.order_id, scanned, loaded, args.dock, int(scanned == args.pallet), int(loaded == args.cartons))
            calculated = records("CALCULATED")
            emitted = records("PICKUP_COMMAND")
            deliveries = records("DOCK_DELIVERY")
            outcome, count = verify(case, rows, scale, live, audit, expected, calculated, emitted, deliveries)
            summary.append(dict(case=case.name, program=case.program, policy=case.policy, job=job, order_id=args.order_id,
                                expected_pallet=args.pallet, scanned_pallet=scanned, expected_cartons=args.cartons,
                                stacked_cartons=loaded, dock=args.dock, pickup_issued=int(bool(emitted)),
                                dock_delivery=int(bool(deliveries)), pickup_after_hold=int(revoked and bool(emitted)),
                                fault=case.fault, publication_lag_units=case.lag, revoked=int(revoked),
                                model_rtt_ms="" if live else case.rtt, outcome=outcome["event"],
                                terminal_ns=outcome["time_ns"], extra_requests=count))
            print(f"{case.name:<26} {outcome['event']:<10} {outcome['time_ns']/NS:9.3f} {count:8}")
        if live:
            with (out/"sst-audit.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["job", "ordinal", "operation", "verdict"])
                writer.writerows(fixture.requests)
    save_csv(out/"summary.csv", list(summary[0]), summary)
    manifest["complete"] = True
    manifest_write()
    print(f"Verified {len(selected)} jobs. Traces: {out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    sub.add_parser("build", help="compile the three C-target LF programs")
    for mode in ("model", "live"):
        p = sub.add_parser(mode)
        p.add_argument("--case", choices=[c.name for c in CASES], action="append", help="repeat to select cases")
        p.add_argument("--out", type=Path, help="new output directory")
        p.add_argument("--order-id", type=int, default=17, help="work order carried by the robots")
        p.add_argument("--pallet", type=int, default=204, help="pallet number on the shipping order")
        p.add_argument("--cartons", type=int, default=12, help="number of cartons ordered")
        p.add_argument("--dock", type=int, default=3, help="destination loading dock")
        if mode == "live":
            p.add_argument("--experiments", type=Path, required=True, help="prepared podc-2027-experiments root")
            p.add_argument("--scale", type=int, default=5, help="milliseconds per scenario unit (default 5)")
    p = sub.add_parser("figures", help="regenerate the vector LF diagrams and trace figures")
    p.add_argument("--traces", type=Path, required=True, help="complete model run, containing event CSVs")
    p.add_argument("--live-traces", type=Path, help="also plot the four measured revocation cases")
    p.add_argument("--out", type=Path, default=ROOT/"runs/figures")
    args = parser.parse_args()
    if args.mode == "build":
        build()
    elif args.mode == "figures":
        from scripts.figures import make_figures
        make_figures(ROOT, PROGRAMS, args.traces.resolve(), args.out.resolve(),
                     args.live_traces.resolve() if args.live_traces else None)
    else:
        run_suite(args)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
