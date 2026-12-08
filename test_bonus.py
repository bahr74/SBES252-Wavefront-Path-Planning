"""Reference tests for custom maps, shortest paths, and replanning."""
from pathlib import Path
from tempfile import TemporaryDirectory
from contextlib import redirect_stdout
from io import StringIO
import random
from maps import *
from bonus_algorithms import *
from test_planner import reference
from main import SMALL_MAP

def assert_path(env, path, start):
    if not path:
        return
    assert path[0] == start and path[-1] == goal_of(env)
    assert all(valid_cell(env,p) for p in path)
    assert all(chebyshev(a,b)==1 for a,b in zip(path,path[1:]))

def main():
    root=Path(__file__).resolve().parent
    rng=random.Random(252)
    cases=[(SMALL_MAP,(13,2)),(load_map(root/"maze.mat"),(45,4))]
    for _ in range(500):
        h,w=rng.randint(2,20),rng.randint(2,20)
        env=[[int(rng.random()<.35) for _ in range(w)] for _ in range(h)]
        env[rng.randrange(h)][rng.randrange(w)]=2
        cases.append((env,(rng.randint(1,h),rng.randint(1,w))))
    for env,start in cases:
        wpath=reference(env,start)[1]
        a=astar(env,start)
        assert len(a.path)==len(wpath)
        assert_path(env,a.path,start)
    print("A* vs independent BFS: 502/502 PASS")
    with TemporaryDirectory() as folder:
        p=Path(folder)/"map.txt"
        env,r,c=make_block_map(10,10,5,24)
        assert make_block_map(10,10,5,24)==(env,r,c)
        save_map(p,env,(r,c))
        assert load_map(p)==env and load_start(p)==(r,c)
        with redirect_stdout(StringIO()):
            result=wavefront(env,(r,c))
        save_map(p,result.values,(r,c),filled=True)
        assert load_map(p)==env
        for invalid in ("2 -1\n0 0","2 invalid\n0 0","2 0\n0","2 2"):
            p.write_text(invalid)
            try: load_map(p)
            except ValueError: pass
            else: raise AssertionError(invalid)
        assert load_map(root/"examples/team_map.txt")
    print("Map read/write, seeded generation, malformed inputs: PASS")
    for algorithm in ("wavefront","astar"):
        robot=Robot([[0]*7 for _ in range(6)]+[[0]*6+[2]],(1,1),algorithm)
        assert robot.step()
        current=robot.position
        target=robot.result.path[1]
        assert robot.toggle_obstacle(target)
        assert target not in robot.result.path and robot.result.path[0]==current
        assert not robot.toggle_obstacle(current)
        assert not robot.toggle_obstacle((7,7))
        assert_path(robot.env,robot.result.path,current)
        while robot.step(): pass
        assert robot.position==(7,7)
        robot=Robot([[0,0,2]],(1,1),algorithm)
        with redirect_stdout(StringIO()):
            assert robot.toggle_obstacle((1,2))
        assert not robot.result.path and not robot.step()
        assert robot.toggle_obstacle((1,2))
        while robot.step(): pass
        assert robot.position==(1,3)
    print("Dynamic obstacle, blocked route, recovery (both algorithms): PASS")

if __name__=="__main__":
    main()
