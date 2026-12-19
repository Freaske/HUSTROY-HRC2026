"""Run deterministic noisy laps, one isolated firmware process per seed."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first", type=int, default=100000)
    parser.add_argument("--count", type=int, default=1000)
    parser.add_argument("--source", type=Path, help="Alternate firmware checkout")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.source:
        run.ROOT = args.source.resolve()
    with tempfile.TemporaryDirectory() as tmp:
        exe = run.build(Path(tmp), firmware_motors=True)
        with ThreadPoolExecutor(max_workers=6) as pool:
            rows = list(pool.map(lambda i: run.invoke(exe, "--trial", i).decode().strip(),
                                 range(args.first, args.first + args.count)))
    header = "seed,mismatch,lag_ms,loss,offset_mm,heading_deg,flip_rate,width_mm,checkpoints,passed,stop_ms,reason,x,y"
    args.out.write_text("\n".join([header, *rows]) + "\n")
    runs = [r.split(",") for r in rows]
    print(sum(int(r[9]) for r in runs), "/", len(rows), Counter(r[11] for r in runs), Counter(r[8] for r in runs))


if __name__ == "__main__":
    main()
