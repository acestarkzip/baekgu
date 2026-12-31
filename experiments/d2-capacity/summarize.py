"""Rebuild paired throughput and motion rates from published aggregate counts."""
import csv
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = "stop forward backward left right turn".split()


def read(name):
    with (ROOT / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def main():
    runs = read("runs.csv")
    motions = defaultdict(dict)
    for row in read("motions.csv"):
        case = row["motion"]
        assert case in CASES and case not in motions[row["id"]]
        motions[row["id"]][case] = row
    sizes = defaultdict(dict)
    seen = set()
    for row in runs:
        key = row["id"]
        assert key not in seen
        seen.add(key)
        if row["result"] != "done":
            assert key not in motions
            continue
        n, seed = int(row["n"]), int(row["seed"])
        assert len(motions[key]) == 6 and float(row["elapsed_s"]) > 0
        assert int(row["min_free_MiB"]) >= 2500
        for rec in motions[key].values():
            for name in ("fell", "over", "out_of_range"):
                assert 0 <= int(rec[name]) <= n
        if row["mode"] == "lean50p8" and row["seconds"] == "10":
            assert seed not in sizes[n]
            sizes[n][seed] = row
    assert set(motions) <= seen
    rates, free = {}, {}
    for n, group in sorted(sizes.items()):
        if not {17, 19} <= group.keys():
            continue
        rates[n] = 2 * n / sum(float(group[s]["elapsed_s"]) for s in (17, 19))
        free[n] = min(int(r["min_free_MiB"]) for r in group.values())
        print(n, sorted(group), round(rates[n], 3), free[n])
    print("fastest", max(rates, key=rates.get), "largest", max(rates))
    candidates = (40000, 43000)
    threshold = 0.97 * max(rates[n] for n in candidates)
    print("preferred", max((n for n in candidates if rates[n] >= threshold), key=free.get))
    for n in candidates:
        for case in CASES:
            data = [motions[r["id"]][case] for r in sizes[n].values()]
            print(n, case, *(round(100 * sum(int(r[k]) for r in data) / (len(data) * n), 3)
                             for k in ("fell", "over", "out_of_range")))


if __name__ == "__main__":
    main()
