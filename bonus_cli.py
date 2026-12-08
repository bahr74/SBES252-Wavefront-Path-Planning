"""Run bonus planning on custom or reproducible random maps."""
import argparse
from pathlib import Path
from maps import load_map, load_start, make_block_map, make_random_map, save_map, copy_with_goal
from bonus_algorithms import wavefront, astar
from main import save_matrix

def main():
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--map")
    source.add_argument("--random", nargs=2, type=int, metavar=("ROWS","COLS"))
    p.add_argument("--start", nargs=2, type=int)
    p.add_argument("--goal", nargs=2, type=int)
    p.add_argument("--blocks", type=int)
    p.add_argument("--obstacles", type=float, default=.25)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--algorithm", choices=("wavefront","astar","both"), default="both")
    p.add_argument("--out", default="bonus_outputs/custom")
    args = p.parse_args()
    try:
        if args.map:
            env, start = load_map(args.map), load_start(args.map)
        else:
            env,r,c = (make_block_map(*args.random,args.blocks,args.seed)
                       if args.blocks is not None else
                       make_random_map(*args.random,args.obstacles,args.seed))
            start=(r,c)
        if args.start:
            start=tuple(args.start)
        if start is None:
            p.error("Supply --start ROW COL for this map.")
        if args.goal:
            env=copy_with_goal(env,*args.goal)
        out=Path(args.out)
        out.mkdir(parents=True,exist_ok=True)
        save_map(out/"map.txt",env,start)
        for name,fn in [("wavefront",wavefront),("astar",astar)]:
            if args.algorithm not in (name,"both"):
                continue
            result=fn(env,start)
            save_matrix(out/(name+"_trajectory.txt"),result.path)
            if result.values is not None:
                save_matrix(out/"value_map.txt",result.values)
            print(f"{name}: moves={result.moves}, expanded={result.expanded}, time={result.milliseconds:.3f} ms")
    except (ValueError,OSError) as exc:
        p.error(str(exc))

if __name__=="__main__":
    main()
