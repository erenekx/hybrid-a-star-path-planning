"""
timeseries.py
─────────────────────────────────────────────────────────────────────────────
Generates two time-series plots the professor requested:
  1. Nodes expanded over search iterations
  2. Obstacle clearance distance along the planned path

Run with:  python timeseries.py
Output  :  timeseries_nodes.png  +  timeseries_clearance.png
─────────────────────────────────────────────────────────────────────────────
"""

import time
import math
import heapq
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from distance_map import compute_distance_map


# ── Same map as main.py ───────────────────────────────────────────────────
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


# ── Instrumented A* — logs node count at every expansion ─────────────────
def astar_instrumented(grid, start, goal):
    """
    Standard A* that records cumulative nodes expanded at each step.
    Returns: path, node_log (list of cumulative node counts)
    """
    from heapq import heappush, heappop

    rows, cols = grid.shape
    open_set   = []
    came_from  = {}
    g_score    = {start: 0}

    def h(a, b):
        return math.hypot(a[0]-b[0], a[1]-b[1])

    heappush(open_set, (h(start, goal), start))
    closed = set()
    node_log = []
    count = 0

    while open_set:
        _, current = heappop(open_set)
        if current in closed:
            continue
        closed.add(current)
        count += 1
        node_log.append(count)

        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path, node_log

        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1),
                       (-1,-1),(-1,1),(1,-1),(1,1)]:
            nb = (current[0]+dx, current[1]+dy)
            if 0<=nb[0]<rows and 0<=nb[1]<cols and grid[nb[0],nb[1]]==0:
                tentative_g = g_score[current] + math.hypot(dx,dy)
                if tentative_g < g_score.get(nb, float('inf')):
                    came_from[nb] = current
                    g_score[nb]   = tentative_g
                    heappush(open_set, (tentative_g + h(nb, goal), nb))

    return None, node_log


# ── Instrumented Hybrid A* — logs node count at every expansion ───────────
def hybrid_astar_instrumented(start, goal, grid,
                               dynamic_obstacles=None, dt=0.5):
    """
    Hybrid A* that records cumulative nodes expanded at each iteration.
    Shares all parameters with the original hybrid_astar.py.
    Returns: path_x, path_y, node_log
    """
    L         = 2.7
    MAX_STEER = 0.6
    XY_RES    = 0.5
    YAW_RES   = np.deg2rad(15.0)

    class Node:
        def __init__(self, xi, yi, yawi, x, y, yaw,
                     direction, steer, parent, cost, t=0.0):
            self.x_idx=xi; self.y_idx=yi; self.yaw_idx=yawi
            self.x=x; self.y=y; self.yaw=yaw
            self.direction=direction; self.steer=steer
            self.parent_index=parent; self.cost=cost; self.time=t

    def bicycle(x, y, yaw, steer, v, dt):
        x   += v * math.cos(yaw) * dt
        y   += v * math.sin(yaw) * dt
        yaw += (v / L) * math.tan(steer) * dt
        yaw  = (yaw + math.pi) % (2*math.pi) - math.pi
        return x, y, yaw

    def collision(node):
        W=1.85; LF=3.0; LB=1.0
        pts = [(LF,W/2),(LF,-W/2),(-LB,W/2),(-LB,-W/2),(0,0)]
        for dx,dy in pts:
            cx = node.x + dx*math.cos(node.yaw) - dy*math.sin(node.yaw)
            cy = node.y + dx*math.sin(node.yaw) + dy*math.cos(node.yaw)
            ix = int(round(cx/2.5)); iy = int(round(cy/2.5))
            if ix<0 or ix>=grid.shape[0] or iy<0 or iy>=grid.shape[1]:
                return True
            if grid[ix,iy] >= 1.0:
                return True
        if dynamic_obstacles:
            for obs in dynamic_obstacles:
                px = obs['x'] + obs['vx']*node.time
                py = obs['y'] + obs['vy']*node.time
                if math.hypot(node.x-px, node.y-py) < obs['radius']:
                    return True
        return False

    sn = Node(int(round(start[0]/XY_RES)),
              int(round(start[1]/XY_RES)),
              int(round(start[2]/YAW_RES)),
              start[0], start[1], start[2], 1, 0.0, None, 0.0)

    s_idx   = (sn.x_idx, sn.y_idx, sn.yaw_idx, sn.direction)
    open_s  = {s_idx: sn}
    closed_s= {}
    pq      = [(sn.cost, s_idx)]
    node_log= []
    count   = 0

    steers = np.linspace(-MAX_STEER, MAX_STEER, 5)
    vels   = [1.5, 0.0, -1.5]

    while pq:
        _, cidx = heapq.heappop(pq)
        if cidx not in open_s:
            continue
        cn = open_s.pop(cidx)
        closed_s[cidx] = cn
        count += 1
        node_log.append(count)

        if math.hypot(cn.x-goal[0], cn.y-goal[1]) < 2.0:
            # Reconstruct
            px, py = [], []
            curr = cn
            while curr is not None:
                px.append(curr.x); py.append(curr.y)
                curr = closed_s.get(curr.parent_index)
            px.reverse(); py.reverse()
            return px, py, node_log

        for v in vels:
            cur_steers = [0.0] if v == 0.0 else steers
            for st in cur_steers:
                nx, ny, nyaw = bicycle(cn.x, cn.y, cn.yaw, st, v, dt)
                nt = cn.time + dt
                direction = cn.direction if v==0.0 else (1 if v>0 else -1)
                gc = 0.0 if direction==cn.direction else 2.5
                rc = 0.0 if direction==1 else 1.5
                sc = abs(st)*0.5
                wc = 0.5 if v==0.0 else 0.0
                cost = cn.cost + (abs(v)*dt if v!=0.0 else dt) + sc+gc+rc+wc

                nn = Node(int(round(nx/XY_RES)), int(round(ny/XY_RES)),
                          int(round(nyaw/YAW_RES)),
                          nx, ny, nyaw, direction, st, None, cost, nt)

                if collision(nn):
                    continue
                n_idx = (nn.x_idx, nn.y_idx, nn.yaw_idx, nn.direction)
                if n_idx in closed_s:
                    continue
                if n_idx not in open_s or open_s[n_idx].cost > nn.cost:
                    nn.parent_index = cidx
                    open_s[n_idx]   = nn
                    h = math.hypot(nn.x-goal[0], nn.y-goal[1]) * 1.2
                    heapq.heappush(pq, (nn.cost+h, n_idx))

    return None, None, node_log


# ── Plot 1: Nodes expanded over search iterations ────────────────────────
def plot_nodes_over_time(baseline_log, hybrid_log):
    fig, ax = plt.subplots(figsize=(10, 5))

    ax.plot(range(1, len(baseline_log)+1), baseline_log,
            color='#E74C3C', linewidth=2, label='Standard A*', alpha=0.85)
    ax.plot(range(1, len(hybrid_log)+1), hybrid_log,
            color='#2ECC71', linewidth=2, label='Enhanced Hybrid A*', alpha=0.85)

    ax.set_xlabel('Search Iteration', fontsize=12)
    ax.set_ylabel('Cumulative Nodes Expanded', fontsize=12)
    ax.set_title('Nodes Expanded Over Search Iterations\n'
                 'Standard A* vs Enhanced Hybrid A*',
                 fontsize=13, fontweight='bold')
    ax.legend(fontsize=11)
    ax.grid(True, alpha=0.3)

    # Annotate final node counts
    ax.annotate(f'Final: {baseline_log[-1]} nodes',
                xy=(len(baseline_log), baseline_log[-1]),
                xytext=(-80, 10), textcoords='offset points',
                fontsize=9, color='#E74C3C',
                arrowprops=dict(arrowstyle='->', color='#E74C3C'))

    ax.annotate(f'Final: {hybrid_log[-1]} nodes',
                xy=(len(hybrid_log), hybrid_log[-1]),
                xytext=(10, -20), textcoords='offset points',
                fontsize=9, color='#2ECC71',
                arrowprops=dict(arrowstyle='->', color='#2ECC71'))

    plt.tight_layout()
    plt.savefig('timeseries_nodes.png', dpi=200, bbox_inches='tight')
    plt.close()
    print("Saved: timeseries_nodes.png")


# ── Plot 2: Clearance distance along the planned path ────────────────────
def plot_clearance_along_path(baseline_path, hybrid_path_x, hybrid_path_y,
                               distance_map):
    CELL_SIZE = 2.5

    # Baseline clearance at each step
    base_clear = [distance_map[p[0]][p[1]] for p in baseline_path]
    base_dist  = [0.0]
    for i in range(1, len(baseline_path)):
        d = math.hypot(baseline_path[i][0]-baseline_path[i-1][0],
                       baseline_path[i][1]-baseline_path[i-1][1])
        base_dist.append(base_dist[-1] + d)

    # Hybrid clearance at each step
    hybrid_clear = []
    for i in range(len(hybrid_path_x)):
        ix = min(int(round(hybrid_path_x[i]/CELL_SIZE)), 24)
        iy = min(int(round(hybrid_path_y[i]/CELL_SIZE)), 24)
        hybrid_clear.append(distance_map[ix][iy])

    hybrid_dist = [0.0]
    for i in range(1, len(hybrid_path_x)):
        d = math.hypot(hybrid_path_x[i]-hybrid_path_x[i-1],
                       hybrid_path_y[i]-hybrid_path_y[i-1])
        hybrid_dist.append(hybrid_dist[-1] + d)

    fig, ax = plt.subplots(figsize=(10, 5))

    ax.plot(base_dist, base_clear,
            color='#E74C3C', linewidth=2,
            label='Standard A*', alpha=0.85)
    ax.plot(hybrid_dist, hybrid_clear,
            color='#2ECC71', linewidth=2,
            label='Enhanced Hybrid A*', alpha=0.85)

    # Minimum clearance lines
    ax.axhline(y=min(base_clear), color='#E74C3C',
               linestyle='--', linewidth=1, alpha=0.6,
               label=f'Min Clearance A* = {min(base_clear):.2f} m')
    ax.axhline(y=min(hybrid_clear), color='#2ECC71',
               linestyle='--', linewidth=1, alpha=0.6,
               label=f'Min Clearance Hybrid = {min(hybrid_clear):.2f} m')

    # Safety threshold line
    ax.axhline(y=0.5, color='#F39C12', linestyle=':',
               linewidth=1.5, alpha=0.8, label='Safety Threshold (0.5 m)')

    ax.set_xlabel('Distance Along Path (m)', fontsize=12)
    ax.set_ylabel('Obstacle Clearance (m)', fontsize=12)
    ax.set_title('Obstacle Clearance Distance Along Planned Path\n'
                 'Standard A* vs Enhanced Hybrid A*',
                 fontsize=13, fontweight='bold')
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)
    ax.set_ylim(bottom=0)

    plt.tight_layout()
    plt.savefig('timeseries_clearance.png', dpi=200, bbox_inches='tight')
    plt.close()
    print("Saved: timeseries_clearance.png")


# ── Main ──────────────────────────────────────────────────────────────────
def main():
    print("Generating time-series data...")
    grid         = create_maze_map()
    distance_map = compute_distance_map(grid)

    start = (2, 2)
    goal  = (22, 22)
    CELL_SIZE = 2.5

    # Standard A* instrumented
    print("Running instrumented Standard A*...")
    t0 = time.time()
    baseline_path, baseline_log = astar_instrumented(grid, start, goal)
    print(f"  Done in {time.time()-t0:.4f}s | Nodes: {len(baseline_log)}")

    # Hybrid A* instrumented
    print("Running instrumented Enhanced Hybrid A*...")
    start_h = [start[0]*CELL_SIZE, start[1]*CELL_SIZE, 0.0]
    goal_h  = [goal[0]*CELL_SIZE,  goal[1]*CELL_SIZE,  0.0]
    moving  = [{'x':25.0,'y':15.0,'vx':0.0,'vy':1.0,'radius':1.5}]

    t0 = time.time()
    hx, hy, hybrid_log = hybrid_astar_instrumented(
        start_h, goal_h, grid, dynamic_obstacles=moving, dt=0.5
    )
    print(f"  Done in {time.time()-t0:.4f}s | Nodes: {len(hybrid_log)}")

    if baseline_path and hx:
        print("\nGenerating Plot 1: Nodes expanded over iterations...")
        plot_nodes_over_time(baseline_log, hybrid_log)

        print("Generating Plot 2: Clearance along path...")
        plot_clearance_along_path(baseline_path, hx, hy, distance_map)

        print("\nDone! Files saved:")
        print("  timeseries_nodes.png")
        print("  timeseries_clearance.png")
    else:
        print("ERROR: One or both algorithms failed to find a path.")


if __name__ == '__main__':
    main()
