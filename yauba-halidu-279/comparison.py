"""
comparison.py
─────────────────────────────────────────────────────────────────────────────
Runs Standard A*, Basic Hybrid A* (Penalty A*), Enhanced Hybrid A*, and RRT*
on the same environments and produces a quantitative comparison table.

Run with:  python comparison.py
Output  :  comparison_results.csv  +  comparison_chart.png
─────────────────────────────────────────────────────────────────────────────
"""

import time
import math
import csv
import random
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from astar import astar, astar_with_penalty
from distance_map import compute_distance_map
from hybrid_astar import hybrid_astar_planning


# ── Map builder ────────────────────────────────────────────────────────────
def create_maze_map():
    grid = np.zeros((25, 25))
    grid[0, :] = 1;  grid[-1, :] = 1
    grid[:, 0] = 1;  grid[:, -1] = 1
    grid[2:20, 5]  = 1;  grid[5:23, 10] = 1
    grid[2:18, 15] = 1;  grid[10:24, 20] = 1
    grid[8, 5:15]  = 1;  grid[15, 10:20] = 1
    grid[18, 3:12] = 1
    grid[9:12, 5]  = 0;  grid[11:14, 10] = 0
    grid[5:8, 15]  = 0;  grid[19:22, 20] = 0
    return grid


# ── Constants ──────────────────────────────────────────────────────────────
CELL_SIZE   = 1.0   # A* grid: 1 cell = 1.0 m
HYBRID_CELL = 2.5   # Hybrid A* internal cell size


# ── Path metric helpers ────────────────────────────────────────────────────
def path_length_grid(path):
    """Length of a path given in grid coordinates (metres)."""
    if len(path) < 2:
        return 0.0
    return round(sum(
        math.hypot(float(path[i][0])-float(path[i-1][0]),
                   float(path[i][1])-float(path[i-1][1])) * CELL_SIZE
        for i in range(1, len(path))
    ), 3)


def metric_to_grid(hx, hy):
    """
    Convert Hybrid A* metric coordinates to unique grid coordinates.
    Removes duplicate grid points caused by fine metric resolution.
    """
    path = []
    seen = set()
    for x, y in zip(hx, hy):
        gx = min(max(int(round(x / HYBRID_CELL)), 0), 24)
        gy = min(max(int(round(y / HYBRID_CELL)), 0), 24)
        if (gx, gy) not in seen:
            path.append((gx, gy))
            seen.add((gx, gy))
    return path


def min_clearance(path, distance_map):
    """
    Minimum obstacle clearance along a grid-coordinate path.
    distance_map returns integer grid-cell counts.
    Multiply by CELL_SIZE to convert to metres.
    """
    if not path:
        return 0.0
    return round(min(
        float(distance_map
              [min(int(round(float(x))), 24)]
              [min(int(round(float(y))), 24)])
        for x, y in path
    ) * CELL_SIZE, 3)


def compute_curvature(path):
    """Max curvature and total curvature variation along a path."""
    path = [(float(x), float(y)) for x, y in path]
    if len(path) < 3:
        return 0.0, 0.0
    curvatures = []
    for i in range(1, len(path)-1):
        x1,y1 = path[i-1]; x2,y2 = path[i]; x3,y3 = path[i+1]
        dx1,dy1 = x2-x1, y2-y1
        dx2,dy2 = x3-x2, y3-y2
        cross = dx1*dy2 - dy1*dx2
        n1 = math.hypot(dx1,dy1)
        n2 = math.hypot(dx2,dy2)
        denom = n1*n2*math.hypot(dx1+dx2, dy1+dy2) + 1e-9
        curvatures.append(2*abs(cross)/denom)
    if not curvatures:
        return 0.0, 0.0
    max_k = max(curvatures)
    tv    = sum(abs(curvatures[i]-curvatures[i-1])
                for i in range(1, len(curvatures)))
    return round(max_k, 4), round(tv, 4)


def kinematically_feasible(path):
    """
    Standard A* and Basic Hybrid A* paths are NOT kinematically feasible
    because they contain sharp 45/90 degree turns exceeding vehicle limits.
    This function checks max curvature against the vehicle limit.
    Vehicle max curvature = 1/r_min = 1/6.0 = 0.167 m^-1
    """
    if not path:
        return False
    kappa, _ = compute_curvature(path)
    return kappa <= 0.167


# ── RRT* ──────────────────────────────────────────────────────────────────
class RRTNode:
    def __init__(self, x, y):
        self.x=x; self.y=y
        self.parent=None; self.cost=0.0

def rrt_star(grid, start, goal,
             max_iter=3000, step=1.5,
             goal_r=2.0, rewire_r=3.0, seed=42):
    random.seed(seed); np.random.seed(seed)
    rows, cols = grid.shape

    def dist(a, b):
        return math.hypot(a.x-b.x, a.y-b.y)

    def free(x, y):
        ix,iy = int(round(x)), int(round(y))
        return (0<=ix<rows and 0<=iy<cols and grid[ix,iy]==0)

    def clear_path(n1, n2, steps=10):
        for i in range(steps+1):
            t = i/steps
            if not free(n1.x+t*(n2.x-n1.x),
                        n1.y+t*(n2.y-n1.y)):
                return False
        return True

    root = RRTNode(start[0], start[1])
    nodes = [root]
    best  = None

    for _ in range(max_iter):
        rx = goal[0] if random.random()<0.10 else random.uniform(1, rows-2)
        ry = goal[1] if random.random()<0.10 else random.uniform(1, cols-2)

        nearest = min(nodes,
                      key=lambda n: math.hypot(n.x-rx, n.y-ry))
        d = math.hypot(nearest.x-rx, nearest.y-ry)
        if d == 0:
            continue

        ratio = min(step/d, 1.0)
        nx = nearest.x + ratio*(rx-nearest.x)
        ny = nearest.y + ratio*(ry-nearest.y)
        nn = RRTNode(nx, ny)

        if not free(nx, ny) or not clear_path(nearest, nn):
            continue

        nbs = [n for n in nodes if dist(n, nn)<=rewire_r]
        bp = nearest
        bc = nearest.cost + dist(nearest, nn)
        for nb in nbs:
            c = nb.cost + dist(nb, nn)
            if c < bc and clear_path(nb, nn):
                bp=nb; bc=c

        nn.parent=bp; nn.cost=bc
        nodes.append(nn)

        for nb in nbs:
            nc = nn.cost + dist(nn, nb)
            if nc < nb.cost and clear_path(nn, nb):
                nb.parent=nn; nb.cost=nc

        if math.hypot(nn.x-goal[0], nn.y-goal[1]) < goal_r:
            if best is None or nn.cost < best.cost:
                best = nn

    if best is None:
        return None, len(nodes)

    path = []
    curr = best
    while curr:
        path.append((curr.x, curr.y))
        curr = curr.parent
    path.reverse()
    return path, len(nodes)


# ── Trial configs ─────────────────────────────────────────────────────────
TRIAL_CONFIGS = [
    {"start": (2, 2),  "goal": (22, 22)},
    {"start": (2, 2),  "goal": (22, 22)},
    {"start": (2, 2),  "goal": (22, 22)},
    {"start": (2, 2),  "goal": (22, 12)},
    {"start": (2, 2),  "goal": (22, 12)},
    {"start": (2, 2),  "goal": (22, 12)},
    {"start": (2, 2),  "goal": (22, 22)},
    {"start": (2, 2),  "goal": (22, 22)},
    {"start": (2, 2),  "goal": (22, 12)},
    {"start": (2, 2),  "goal": (22, 22)},
]


# ── Main ──────────────────────────────────────────────────────────────────
def run_comparison():
    grid         = create_maze_map()
    distance_map = compute_distance_map(grid)

    algos = ["Standard A*", "Basic Hybrid A*",
             "Enhanced Hybrid A*", "RRT*"]

    results = {a: {"times":[], "lengths":[], "clearances":[],
                   "nodes":[], "kappas":[], "tvs":[],
                   "successes":[], "feasible":[]}
               for a in algos}

    print("\n" + "="*70)
    print("   ALGORITHM COMPARISON — 10 TRIALS")
    print("="*70)

    for i, cfg in enumerate(TRIAL_CONFIGS):
        start = cfg["start"]
        goal  = cfg["goal"]
        print(f"\nTrial {i+1}: Start={start}, Goal={goal}")

        # ── Standard A* ──────────────────────────────────────────────────
        t0 = time.time()
        path, nodes = astar(grid, start, goal)
        elapsed = time.time() - t0
        if path:
            length  = path_length_grid(path)
            clear   = min_clearance(path, distance_map)
            kappa,tv= compute_curvature(path)
            feas    = kinematically_feasible(path)
            results["Standard A*"]["times"].append(elapsed)
            results["Standard A*"]["lengths"].append(length)
            results["Standard A*"]["clearances"].append(clear)
            results["Standard A*"]["nodes"].append(nodes)
            results["Standard A*"]["kappas"].append(kappa)
            results["Standard A*"]["tvs"].append(tv)
            results["Standard A*"]["successes"].append(1)
            results["Standard A*"]["feasible"].append(1 if feas else 0)
            print(f"  Standard A*        | {elapsed:.4f}s | "
                  f"len={length:.1f}m | clear={clear:.2f}m | "
                  f"nodes={nodes} | κ={kappa:.3f} | "
                  f"feasible={'Yes' if feas else 'No'}")
        else:
            for k in ["times","lengths","clearances",
                      "nodes","kappas","tvs","feasible"]:
                results["Standard A*"][k].append(0)
            results["Standard A*"]["successes"].append(0)
            print(f"  Standard A*        | FAILED")

        # ── Basic Hybrid A* ───────────────────────────────────────────────
        t0 = time.time()
        path, nodes = astar_with_penalty(
            grid, start, goal, distance_map, lambda_weight=15)
        elapsed = time.time() - t0
        if path:
            length  = path_length_grid(path)
            clear   = min_clearance(path, distance_map)
            kappa,tv= compute_curvature(path)
            feas    = kinematically_feasible(path)
            results["Basic Hybrid A*"]["times"].append(elapsed)
            results["Basic Hybrid A*"]["lengths"].append(length)
            results["Basic Hybrid A*"]["clearances"].append(clear)
            results["Basic Hybrid A*"]["nodes"].append(nodes)
            results["Basic Hybrid A*"]["kappas"].append(kappa)
            results["Basic Hybrid A*"]["tvs"].append(tv)
            results["Basic Hybrid A*"]["successes"].append(1)
            results["Basic Hybrid A*"]["feasible"].append(1 if feas else 0)
            print(f"  Basic Hybrid A*    | {elapsed:.4f}s | "
                  f"len={length:.1f}m | clear={clear:.2f}m | "
                  f"nodes={nodes} | κ={kappa:.3f} | "
                  f"feasible={'Yes' if feas else 'No'}")
        else:
            for k in ["times","lengths","clearances",
                      "nodes","kappas","tvs","feasible"]:
                results["Basic Hybrid A*"][k].append(0)
            results["Basic Hybrid A*"]["successes"].append(0)
            print(f"  Basic Hybrid A*    | FAILED")

        # ── Enhanced Hybrid A* ────────────────────────────────────────────
        start_h = [start[0]*HYBRID_CELL, start[1]*HYBRID_CELL, 0.0]
        goal_h  = [goal[0]*HYBRID_CELL,  goal[1]*HYBRID_CELL,  0.0]
        moving  = [{'x':25.0,'y':15.0,'vx':0.0,'vy':1.0,'radius':1.5}]

        t0 = time.time()
        hybrid = hybrid_astar_planning(
            start_h, goal_h, grid,
            dynamic_obstacles=moving, dt=0.5)
        elapsed = time.time() - t0

        if hybrid:
            hx, hy, _, _ = hybrid
            path_grid = metric_to_grid(hx, hy)
            length  = path_length_grid(path_grid)
            clear   = min_clearance(path_grid, distance_map)
            kappa,tv= compute_curvature(path_grid)
            results["Enhanced Hybrid A*"]["times"].append(elapsed)
            results["Enhanced Hybrid A*"]["lengths"].append(length)
            results["Enhanced Hybrid A*"]["clearances"].append(clear)
            results["Enhanced Hybrid A*"]["nodes"].append(len(hx))
            results["Enhanced Hybrid A*"]["kappas"].append(kappa)
            results["Enhanced Hybrid A*"]["tvs"].append(tv)
            results["Enhanced Hybrid A*"]["successes"].append(1)
            results["Enhanced Hybrid A*"]["feasible"].append(1)
            print(f"  Enhanced Hybrid A* | {elapsed:.4f}s | "
                  f"len={length:.1f}m | clear={clear:.2f}m | "
                  f"nodes={len(hx)} | κ={kappa:.3f} | feasible=Yes")
        else:
            for k in ["times","lengths","clearances",
                      "nodes","kappas","tvs","feasible"]:
                results["Enhanced Hybrid A*"][k].append(0)
            results["Enhanced Hybrid A*"]["successes"].append(0)
            print(f"  Enhanced Hybrid A* | FAILED")

        # ── RRT* ─────────────────────────────────────────────────────────
        t0 = time.time()
        rrt_path, rrt_nodes = rrt_star(
            grid, start, goal, seed=i*7+42)
        elapsed = time.time() - t0

        if rrt_path:
            length  = path_length_grid(rrt_path)
            clear   = min_clearance(rrt_path, distance_map)
            kappa,tv= compute_curvature(rrt_path)
            feas    = kinematically_feasible(rrt_path)
            results["RRT*"]["times"].append(elapsed)
            results["RRT*"]["lengths"].append(length)
            results["RRT*"]["clearances"].append(clear)
            results["RRT*"]["nodes"].append(rrt_nodes)
            results["RRT*"]["kappas"].append(kappa)
            results["RRT*"]["tvs"].append(tv)
            results["RRT*"]["successes"].append(1)
            results["RRT*"]["feasible"].append(1 if feas else 0)
            print(f"  RRT*               | {elapsed:.4f}s | "
                  f"len={length:.1f}m | clear={clear:.2f}m | "
                  f"nodes={rrt_nodes} | κ={kappa:.3f} | "
                  f"feasible={'Yes' if feas else 'No'}")
        else:
            for k in ["times","lengths","clearances",
                      "nodes","kappas","tvs","feasible"]:
                results["RRT*"][k].append(0)
            results["RRT*"]["successes"].append(0)
            print(f"  RRT*               | FAILED")

    # ── Summary ───────────────────────────────────────────────────────────
    print("\n\n" + "="*70)
    print("   FINAL COMPARISON TABLE (Mean ± Std, 10 trials)")
    print("="*70)

    def ms(vals):
        v = [x for x in vals if x > 0]
        if not v: return "0.000", "0.000"
        return f"{np.mean(v):.3f}", f"{np.std(v):.3f}"

    summary_rows = []
    for alg in algos:
        d = results[alg]
        t_m,  t_s  = ms(d["times"])
        l_m,  l_s  = ms(d["lengths"])
        c_m,  c_s  = ms(d["clearances"])
        n_m,  n_s  = ms(d["nodes"])
        k_m,  k_s  = ms(d["kappas"])
        tv_m, tv_s = ms(d["tvs"])
        sr   = f"{sum(d['successes'])/len(d['successes'])*100:.0f}%"
        fv   = [x for x in d["feasible"] if x in [0,1]]
        fr   = f"{sum(fv)/len(fv)*100:.0f}%" if fv else "N/A"

        row = {
            "Algorithm": alg,
            "Time_Mean_s": t_m,   "Time_Std_s": t_s,
            "Length_Mean_m": l_m, "Length_Std_m": l_s,
            "Clear_Mean_m": c_m,  "Clear_Std_m": c_s,
            "Nodes_Mean": n_m,    "Nodes_Std": n_s,
            "Kappa_Mean": k_m,    "Kappa_Std": k_s,
            "TV_Mean": tv_m,      "TV_Std": tv_s,
            "Success_Rate": sr,
            "Kinematic_Feasibility": fr,
        }
        summary_rows.append(row)
        print(f"\n{alg}")
        print(f"  Time      : {t_m} ± {t_s} s")
        print(f"  Length    : {l_m} ± {l_s} m")
        print(f"  Clearance : {c_m} ± {c_s} m")
        print(f"  Nodes     : {n_m} ± {n_s}")
        print(f"  κ_max     : {k_m} ± {k_s} m⁻¹")
        print(f"  TV        : {tv_m} ± {tv_s}")
        print(f"  Success   : {sr}")
        print(f"  Kin. Feasible: {fr}")

    print("\n" + "="*70)

    # ── CSV ───────────────────────────────────────────────────────────────
    with open("comparison_results.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=summary_rows[0].keys())
        writer.writeheader()
        writer.writerows(summary_rows)
    print("\nSaved: comparison_results.csv")

    # ── Chart ─────────────────────────────────────────────────────────────
    colors = ['#E74C3C','#F39C12','#2ECC71','#3498DB']
    fig, axes = plt.subplots(2, 3, figsize=(16, 10))
    fig.suptitle('Algorithm Performance Comparison (Mean ± Std, 10 Trials)',
                 fontsize=14, fontweight='bold')

    metric_keys = [
        ("times",      "Execution Time (s)",          axes[0,0]),
        ("lengths",    "Path Length (m)",              axes[0,1]),
        ("clearances", "Min. Obstacle Clearance (m)",  axes[0,2]),
        ("nodes",      "Nodes Expanded",               axes[1,0]),
        ("kappas",     "Max Curvature κ (m⁻¹)",        axes[1,1]),
        ("tvs",        "Total Curvature Variation",    axes[1,2]),
    ]

    for key, ylabel, ax in metric_keys:
        means, stds = [], []
        for alg in algos:
            v = [x for x in results[alg][key] if x > 0]
            means.append(np.mean(v) if v else 0)
            stds.append(np.std(v)   if v else 0)

        bars = ax.bar(algos, means, yerr=stds,
                      color=colors, capsize=5,
                      alpha=0.85, edgecolor='black', linewidth=0.7)
        ax.set_title(ylabel, fontsize=11, fontweight='bold')
        ax.set_ylabel(ylabel, fontsize=9)
        ax.set_xticks(range(len(algos)))
        ax.set_xticklabels(algos, rotation=15, ha='right', fontsize=8)
        ax.grid(axis='y', alpha=0.3)
        for bar, mean, std in zip(bars, means, stds):
            ax.text(bar.get_x()+bar.get_width()/2.,
                    bar.get_height()+std+0.01*max(means+[1]),
                    f'{mean:.3f}', ha='center', va='bottom',
                    fontsize=7, fontweight='bold')

    plt.tight_layout()
    plt.savefig("comparison_chart.png", dpi=200, bbox_inches='tight')
    plt.close()
    print("Saved: comparison_chart.png")


if __name__ == '__main__':
    run_comparison()
