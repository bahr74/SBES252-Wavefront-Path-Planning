"""Benchmark the two algorithms with the same maps and movement rules."""
import csv
from pathlib import Path
from statistics import median
from bonus_algorithms import wavefront, astar
from maps import load_map, make_block_map
from main import SMALL_MAP

ROOT = Path(__file__).resolve().parent

def benchmark(repeats=5):
    cases = [("small", SMALL_MAP, (13,2)),
             ("big", load_map(ROOT/"maze.mat"), (45,4))]
    for seed in (10,20,30):
        env,r,c = make_block_map(40,40,30,seed)
        cases.append((f"random_{seed}",env,(r,c)))
    out = ROOT/"bonus_outputs"
    out.mkdir(exist_ok=True)
    records = []
    for name,env,start in cases:
        results = []
        for label, fn in [("Wavefront",wavefront),("A*",astar)]:
            runs = [fn(env,start) for _ in range(repeats)]
            result = runs[0]
            assert all(run.moves == result.moves for run in runs)
            records.append([name,label,result.moves,result.expanded,
                            round(median(run.milliseconds for run in runs),3)])
            results.append(result)
        assert results[0].moves == results[1].moves, name
    with (out/"comparison.csv").open("w",newline="",encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["map","algorithm","moves","expanded_cells","median_ms"])
        writer.writerows(records)
    for row in records:
        print(*row,sep=" | ")
    import matplotlib.pyplot as plt
    labels = [case[0] for case in cases]
    fig, ax = plt.subplots(1,2,figsize=(11,4))
    for i,(column,title) in enumerate([(3,"Expanded cells"),(4,"Median time (ms)")]):
        x = list(range(len(labels)))
        ax[i].bar([v-.18 for v in x],[records[2*j][column] for j in x],.36,label="Wavefront")
        ax[i].bar([v+.18 for v in x],[records[2*j+1][column] for j in x],.36,label="A*")
        ax[i].set_xticks(x, labels, rotation=25)
        ax[i].set_title(title)
        ax[i].legend()
    fig.tight_layout()
    fig.savefig(out/"comparison.png",dpi=150)
    plt.close(fig)
    return records

if __name__ == "__main__":
    benchmark()
