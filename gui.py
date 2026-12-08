"""Interactive demo: edit a map, animate wavefront, compare A*, and replan."""
import argparse
import random
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path
from PIL import Image, ImageTk
from maps import load_map, load_start, save_map, make_block_map, copy_with_goal
from bonus_algorithms import Robot, wavefront, astar, goal_of, valid_cell
from main import SMALL_MAP

ROOT = Path(__file__).resolve().parent

class MazeApp:
    def __init__(self, root, env=None, start=None, size=32, blocks=16, seed=None):
        self.root = root
        self.root.title("Wavefront | Path Planning Lab")
        self.root.geometry("1080x760")
        self.root.minsize(770, 580)
        self.size, self.blocks, self.seed = size, blocks, seed
        self.algorithm = tk.StringVar(value="wavefront")
        self.mode = tk.StringVar(value="Obstacle")
        self.speed = tk.IntVar(value=50)
        self.status = tk.StringVar()
        self.metrics = tk.StringVar()
        self.playing = False
        self.job = None
        self.robot = None
        self.photo = None
        self.bounds = None

        top = ttk.Frame(root, padding=12)
        top.pack(fill="x")
        ttk.Label(top, text="Path Planning Lab", font=("Segoe UI", 20, "bold")).pack(side="left")
        ttk.Label(top, text="  SBES 252 | Interactive bonus").pack(side="left")
        body = ttk.Frame(root, padding=(12, 0, 12, 12))
        body.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(body, background="#e8edf3", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda event: self.draw())
        self.canvas.bind("<Button-1>", self.edit)
        side = ttk.Frame(body, width=275, padding=(12, 0, 0, 0))
        side.pack(side="right", fill="y")
        ttk.Label(side, text="Map controls", font=("Segoe UI", 12, "bold")).pack(anchor="w")
        for label, callback in [("Small assignment map", self.small),
                                ("Big assignment maze", self.big),
                                ("Generate random map", self.random_map),
                                ("Load map", self.open_map),
                                ("Save map + snapshot", self.save)]:
            ttk.Button(side, text=label, command=callback).pack(fill="x", pady=2)
        ttk.Label(side, text="Click action").pack(anchor="w", pady=(12, 2))
        for mode in ("Obstacle", "Start", "Goal"):
            ttk.Radiobutton(side, text=mode, variable=self.mode, value=mode).pack(anchor="w")
        ttk.Label(side, text="Path algorithm").pack(anchor="w", pady=(12, 2))
        for alg, name in [("wavefront", "Wavefront"), ("astar", "A* (Chebyshev)")]:
            ttk.Radiobutton(side, text=name, variable=self.algorithm, value=alg,
                            command=self.change_algorithm).pack(anchor="w")
        ttk.Label(side, text="Playback").pack(anchor="w", pady=(12, 2))
        controls = ttk.Frame(side)
        controls.pack(fill="x")
        self.play_button = ttk.Button(controls, text="Play", command=self.toggle_play)
        self.play_button.pack(side="left", expand=True, fill="x")
        ttk.Button(controls, text="Step", command=self.step).pack(side="left", expand=True, fill="x")
        ttk.Button(side, text="Restart", command=self.restart).pack(fill="x", pady=2)
        ttk.Button(side, text="Skip wave / show path", command=self.show_path).pack(fill="x", pady=2)
        ttk.Scale(side, from_=10, to=180, variable=self.speed, orient="horizontal").pack(fill="x")
        ttk.Label(side, text="Slow  —  Fast").pack(anchor="center")
        ttk.Separator(side).pack(fill="x", pady=8)
        ttk.Label(side, textvariable=self.metrics, justify="left", wraplength=255).pack(anchor="w")
        ttk.Label(side, textvariable=self.status, wraplength=255, foreground="#234e75").pack(anchor="w", pady=8)
        ttk.Label(side, text="Blue: wall   Green: goal\nCyan: robot   Orange: remaining path\nRed: travelled   Pale blue: wave",
                  justify="left", wraplength=255).pack(anchor="w", side="bottom")
        self.robot = None
        if env is not None:
            self.load(env, start)
        else:
            self.random_map()

    def load(self, env, start):
        self.stop()
        self.robot = Robot(env, start, self.algorithm.get())
        self.initial_env = [row[:] for row in env]
        self.initial_start = start
        self.compare()
        self.shown = 2 if self.algorithm.get() == "wavefront" else None
        self.status.set("Ready — click Play or Step.")
        self.draw()

    def compare(self):
        env, pos = self.robot.env, self.robot.position
        w, a = wavefront(env, pos), astar(env, pos)
        self.comparison_text = (
            f"Wavefront: {w.moves if w.moves is not None else 'no path'} moves\n"
            f"  {w.expanded:,} expanded | {w.milliseconds:.2f} ms\n"
            f"A*: {a.moves if a.moves is not None else 'no path'} moves\n"
            f"  {a.expanded:,} expanded | {a.milliseconds:.2f} ms\n"
            ""
        )

        self.update_metrics()

    def update_metrics(self):
        self.metrics.set(self.comparison_text + f"Replans: {self.robot.replans}  |  Travelled: {len(self.robot.history)-1}")

    def show_path(self):
        self.stop()
        self.shown = None
        self.status.set("Path ready." if self.robot.result.path else "No route.")
        self.draw()

    def small(self):
        self.load(SMALL_MAP, (13, 2))

    def big(self):
        self.load(load_map(ROOT/"maze.mat"), (45, 4))

    def random_map(self):
        try:
            seed = self.seed if self.robot is None and self.seed is not None else random.randrange(1000000)
            env, r, c = make_block_map(self.size, self.size, self.blocks, seed)
            self.load(env, (r, c))
            self.status.set(f"Random map seed: {seed}")
        except ValueError as exc:
            messagebox.showerror("Map error", str(exc))

    def open_map(self):
        path = filedialog.askopenfilename(filetypes=[("Grid maps", "*.txt *.csv *.mat")])
        if not path:
            return
        try:
            env = load_map(path)
            start = load_start(path)
            if start is None:
                start = next(((r+1,c+1) for r,row in enumerate(env)
                              for c,v in enumerate(row) if v == 0), goal_of(env))
            self.load(env, start)
        except (ValueError, OSError) as exc:
            messagebox.showerror("Map error", str(exc))

    def save(self):
        self.stop()
        path = filedialog.asksaveasfilename(defaultextension=".txt", filetypes=[("Text map", "*.txt")])
        if path:
            save_map(path, self.robot.env, self.robot.position)
            img = self.grid_image()
            scale = max(1, 800 // max(img.size))
            img.resize((img.width*scale, img.height*scale), Image.Resampling.NEAREST).save(Path(path).with_suffix(".png"))
            self.status.set(f"Saved {Path(path).name} and PNG.")

    def change_algorithm(self):
        self.stop()
        self.robot.algorithm = self.algorithm.get()
        self.robot.plan()
        self.shown = 2 if self.algorithm.get() == "wavefront" else None
        self.compare()
        self.draw()

    def restart(self):
        self.load(self.initial_env, self.initial_start)

    def edit(self, event):
        if self.bounds is None:
            return
        x, y, width, height = self.bounds
        env = self.robot.env
        rows, cols = len(env), len(env[0])
        if not (x <= event.x < x+width and y <= event.y < y+height):
            return
        cell = (int((event.y-y)*rows/height)+1, int((event.x-x)*cols/width)+1)
        r,c = cell
        mode = self.mode.get()
        if mode == "Obstacle":
            if self.robot.toggle_obstacle(cell):
                self.shown = None
                self.compare()
                self.draw()
                self.status.set("Obstacle changed; replanned from robot position." if self.robot.result.path
                                else "No route. Remove an obstacle to continue.")
        elif mode == "Start":
            if valid_cell(env, cell):
                self.load(env, cell)
        elif mode == "Goal":
            if valid_cell(env, cell):
                self.load(copy_with_goal(env, r, c), self.robot.position)

    def stop(self):
        self.playing = False
        if self.job is not None:
            self.root.after_cancel(self.job)
            self.job = None
        self.play_button.configure(text="Play")

    def toggle_play(self):
        if self.playing:
            self.stop()
        else:
            self.playing = True
            self.play_button.configure(text="Pause")
            self.tick()

    def tick(self):
        self.job = None
        if self.playing and self.advance():
            self.job = self.root.after(max(12, 190-self.speed.get()), self.tick)
        else:
            self.stop()

    def step(self):
        self.stop()
        self.advance()

    def advance(self):
        values = self.robot.result.values
        if self.shown is not None and values is not None:
            max_value = max(max(row) for row in values)
            if self.shown < max_value:
                self.shown += 1
                self.status.set(f"Wave value: {self.shown} / {max_value}")
                self.draw()
                return True
            self.shown = None
        moved = self.robot.step()
        self.update_metrics()
        self.draw()
        self.status.set("Goal reached!" if self.robot.position == goal_of(self.robot.env)
                        else f"Robot at {self.robot.position}" if moved else "No route.")
        return moved

    def grid_image(self):
        robot = self.robot
        env = robot.env
        rows, cols = len(env), len(env[0])
        values = robot.result.values
        remaining = set(robot.result.path) if self.shown is None else set()
        travelled = set(robot.history)
        pixels = []
        for r,row in enumerate(env):
            for c,v in enumerate(row):
                cell = (r+1,c+1)
                if v == 1: color = (24,46,79)
                elif v == 2: color = (43,166,92)
                elif cell == robot.position: color = (0,174,211)
                elif cell in travelled: color = (202,64,50)
                elif cell in remaining: color = (245,169,54)
                elif values and values[r][c] >= 3 and (self.shown is None or values[r][c] <= self.shown):
                    color = (190,218,237)
                else: color = (250,250,250)
                pixels.append(color)
        img = Image.new("RGB", (cols,rows))
        img.putdata(pixels)
        return img

    def draw(self):
        if self.robot is None:
            return
        img = self.grid_image()
        cols, rows = img.size
        scale = min((self.canvas.winfo_width()-12)/cols, (self.canvas.winfo_height()-12)/rows)
        if scale <= 0:
            return
        width, height = max(1,int(cols*scale)), max(1,int(rows*scale))
        x, y = (self.canvas.winfo_width()-width)//2, (self.canvas.winfo_height()-height)//2
        self.bounds = x,y,width,height
        self.photo = ImageTk.PhotoImage(img.resize((width,height), Image.Resampling.NEAREST))
        self.canvas.delete("all")
        self.canvas.create_image(x,y,anchor="nw",image=self.photo)
        values = self.robot.result.values
        if scale >= 17:
            for r in range(rows+1):
                self.canvas.create_line(x,y+r*height/rows,x+width,y+r*height/rows,fill="#8c9aaa")
            for c in range(cols+1):
                self.canvas.create_line(x+c*width/cols,y,x+c*width/cols,y+height,fill="#8c9aaa")
            if values and scale >= 23:
                for r,row in enumerate(values):
                    for c,v in enumerate(row):
                        if v >= 2 and (self.shown is None or v <= self.shown):
                            self.canvas.create_text(x+(c+.5)*width/cols,y+(r+.5)*height/rows,
                                                    text=str(v),font=("Segoe UI",8))

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map")
    parser.add_argument("--start", nargs=2, type=int)
    parser.add_argument("--size", type=int, default=32)
    parser.add_argument("--blocks", type=int, default=16)
    parser.add_argument("--seed", type=int)
    args = parser.parse_args()
    env = load_map(args.map) if args.map else None
    start = tuple(args.start) if args.start else load_start(args.map) if args.map else None
    if env is not None and start is None:
        parser.error("Map has no saved start; use --start ROW COL.")
    root = tk.Tk()
    MazeApp(root, env, start, args.size, args.blocks, args.seed)
    root.mainloop()

if __name__ == "__main__":
    main()
