"""
curvature_viz.py
─────────────────────────────────────────────────────────────────────────────
Generates start-to-goal path figures with curvature visualisation for:
  1. Standard A* path (all 4 scenarios)
  2. Enhanced Hybrid A* path (all 4 scenarios)
  3. Side-by-side comparison with curvature colour map
  4. Dynamic obstacle scenario (Scenario S5)

Run with:  python curvature_viz.py
Output  :  figure_S1_hybrid.png, figure_S2_baseline.png,
           figure_S3_hybrid.png, figure_S4_hybrid.png,
           figure_S5_dynamic.png, figure_curvature_comparison.png
─────────────────────────────────────────────────────────────────────────────
"""

import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
from matplotlib.collections import LineCollection
from matplotlib.patches import FancyArrowPatch

from astar import astar, astar_with_penalty
from distance_map import compute_distance_map
from hybrid_astar import hybrid_astar_planning


# ── Map builder ───────────────────────────────────────────────────────────
def create_maze_map():
    grid = np.zeros((25, 25))
    grid[0,:]=1; grid[-1,:]=1; grid[:,0]=1; grid[:,-1]=1
    grid[2:20,5]=1; grid[5:23,10]=1
    grid[2:18,15]=1; grid[10:24,20]=1
    grid[8,5:15]=1; grid[15,10:20]=1; grid[18,3:12]=1
    grid[9:12,5]=0; grid[11:14,10]=0
    grid[5:8,15]=0; grid[19:22,20]=0
    return grid


def create_variant_map(variant=0):
    grid = create_maze_map()
    if variant == 1:
        grid[3:7,8]=1; grid[12:16,12]=1
    elif variant == 2:
        grid[6:10,3]=1; grid[14:18,18]=1; grid[3:6,18]=1
    elif variant == 3:
        grid[3:8,12]=1; grid[16:20,8]=1
    return grid


# ── Curvature computation ─────────────────────────────────────────────────
def compute_curvature_profile(path):
    """Returns list of curvature values at each path point."""
    if len(path) < 3:
        return [0.0] * len(path)

    curvatures = [0.0]
    for i in range(1, len(path)-1):
        x1,y1 = path[i-1]; x2,y2 = path[i]; x3,y3 = path[i+1]
        dx1,dy1 = x2-x1, y2-y1
        dx2,dy2 = x3-x2, y3-y2
        cross = dx1*dy2 - dy1*dx2
        n1 = math.hypot(dx1,dy1); n2 = math.hypot(dx2,dy2)
        if n1*n2 < 1e-6:
            curvatures.append(0.0)
        else:
            kappa = 2*abs(cross)/(n1*n2*math.hypot(dx1+dx2,dy1+dy2)+1e-9)
            curvatures.append(kappa)
    curvatures.append(curvatures[-1])
    return curvatures


# ── Draw path with curvature colour map ──────────────────────────────────
def draw_path_with_curvature(ax, path_x, path_y, title,
                              start, goal, grid,
                              dynamic_obs=None, cell_size=1.0):
    """
    Draws the occupancy grid and overlays the path coloured by curvature.
    High curvature = red, low curvature = green.
    """
    # Draw grid
    ax.imshow(grid.T, cmap='Greys', origin='lower',
              extent=[0, grid.shape[0]*cell_size,
                      0, grid.shape[1]*cell_size],
              alpha=0.85)

    # Compute curvature profile
    path = list(zip(path_x, path_y))
    curvatures = compute_curvature_profile(path)
    max_k = max(curvatures) if max(curvatures) > 0 else 1.0

    # Draw path as coloured line segments
    points = np.array(path).reshape(-1,1,2)
    segments = np.concatenate([points[:-1], points[1:]], axis=1)
    norm = plt.Normalize(vmin=0, vmax=max_k)
    lc = LineCollection(segments,
                        cmap='RdYlGn_r',
                        norm=norm,
                        linewidth=2.5,
                        alpha=0.9)
    lc.set_array(np.array(curvatures[:-1]))
    ax.add_collection(lc)

    # Colour bar
    cbar = plt.colorbar(lc, ax=ax, shrink=0.6, pad=0.02)
    cbar.set_label('Curvature κ (m⁻¹)', fontsize=8)

    # Start and goal markers
    sx, sy = start[0]*cell_size, start[1]*cell_size
    gx, gy = goal[0]*cell_size,  goal[1]*cell_size
    ax.scatter(sx, sy, c='#2ECC71', s=120, zorder=5,
               edgecolors='black', linewidths=0.8, label='Start')
    ax.scatter(gx, gy, c='#3498DB', s=120, zorder=5,
               marker='*', edgecolors='black', linewidths=0.8, label='Goal')

    # Direction arrow at start
    if len(path) > 1:
        dx = path[1][0]-path[0][0]
        dy = path[1][1]-path[0][1]
        norm_d = math.hypot(dx,dy)
        if norm_d > 0:
            ax.annotate('', xy=(sx+dx/norm_d*1.5, sy+dy/norm_d*1.5),
                        xytext=(sx, sy),
                        arrowprops=dict(arrowstyle='->', color='#2ECC71',
                                        lw=2))

    # Dynamic obstacle marker
    if dynamic_obs:
        for obs in dynamic_obs:
            ax.scatter(obs['x'], obs['y'], c='#F39C12',
                       marker='X', s=200, zorder=6,
                       edgecolors='black', linewidths=0.8,
                       label='Dynamic Obstacle')
            circle = plt.Circle((obs['x'], obs['y']),
                                 obs['radius'], color='#F39C12',
                                 fill=False, linestyle='--',
                                 linewidth=1.2, alpha=0.6)
            ax.add_patch(circle)

    ax.set_title(title, fontsize=11, fontweight='bold', pad=8)
    ax.set_xlabel('X (m)', fontsize=9)
    ax.set_ylabel('Y (m)', fontsize=9)
    ax.legend(fontsize=8, loc='upper right')
    ax.set_xlim(0, grid.shape[0]*cell_size)
    ax.set_ylim(0, grid.shape[1]*cell_size)
    ax.grid(True, alpha=0.2, linewidth=0.5)

    return curvatures


# ── Scenario configurations ───────────────────────────────────────────────
SCENARIOS = [
    {"id":"S1", "start":(2,2),  "goal":(22,22), "variant":0,
     "desc":"Static obstacles, diagonal traversal"},
    {"id":"S2", "start":(2,2),  "goal":(22,12), "variant":0,
     "desc":"Static obstacles, asymmetric goal"},
    {"id":"S3", "start":(2,2),  "goal":(22,22), "variant":1,
     "desc":"Static obstacles, extra wall variant"},
    {"id":"S4", "start":(2,2),  "goal":(22,12), "variant":2,
     "desc":"Static obstacles, denser layout"},
]

CELL_SIZE   = 2.5
MOVING_OBS  = [{'x':25.0,'y':15.0,'vx':0.0,'vy':1.0,'radius':1.5}]


# ── Main ──────────────────────────────────────────────────────────────────
def main():

    print("Generating path figures with curvature visualisation...")

    # ── Figures S1–S4: Individual scenario plots ─────────────────────────
    for sc in SCENARIOS:
        grid         = create_variant_map(sc["variant"])
        distance_map = compute_distance_map(grid)
        start        = sc["start"]
        goal         = sc["goal"]

        start_h = [start[0]*CELL_SIZE, start[1]*CELL_SIZE, 0.0]
        goal_h  = [goal[0]*CELL_SIZE,  goal[1]*CELL_SIZE,  0.0]

        # Baseline A*
        path_base, _ = astar(grid, start, goal)

        # Enhanced Hybrid A*
        hybrid = hybrid_astar_planning(
            start_h, goal_h, grid,
            dynamic_obstacles=MOVING_OBS, dt=0.5
        )

        if not path_base or not hybrid:
            print(f"  {sc['id']}: skipped (path not found)")
            continue

        hx, hy, _, _ = hybrid

        # Side-by-side comparison figure
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 7))
        fig.suptitle(
            f"Scenario {sc['id']}: {sc['desc']}\n"
            f"Start {start} → Goal {goal}  |  Path coloured by curvature",
            fontsize=12, fontweight='bold'
        )

        # Baseline A* (grid coordinates)
        base_x = [p[0] for p in path_base]
        base_y = [p[1] for p in path_base]
        draw_path_with_curvature(
            ax1, base_x, base_y,
            f"Standard A* — {sc['id']}",
            start, goal, grid,
            cell_size=1.0
        )

        # Enhanced Hybrid A* (metric coordinates)
        draw_path_with_curvature(
            ax2, hx, hy,
            f"Enhanced Hybrid A* — {sc['id']}",
            start, goal, grid,
            dynamic_obs=MOVING_OBS,
            cell_size=CELL_SIZE
        )

        plt.tight_layout()
        fname = f"figure_{sc['id']}.png"
        plt.savefig(fname, dpi=200, bbox_inches='tight')
        plt.close()
        print(f"  Saved: {fname}")

    # ── Figure S5: Dynamic obstacle scenario (60x60 equivalent) ──────────
    print("Generating Figure S5: Dynamic obstacle scenario...")
    grid_dyn = create_maze_map()

    start_s5 = (2, 2)
    goal_s5  = (22, 22)
    start_h5 = [start_s5[0]*CELL_SIZE, start_s5[1]*CELL_SIZE, 0.0]
    goal_h5  = [goal_s5[0]*CELL_SIZE,  goal_s5[1]*CELL_SIZE,  0.0]

    hybrid5 = hybrid_astar_planning(
        start_h5, goal_h5, grid_dyn,
        dynamic_obstacles=MOVING_OBS, dt=0.5
    )

    if hybrid5:
        hx5, hy5, _, ht5 = hybrid5

        fig, ax = plt.subplots(figsize=(9, 9))

        draw_path_with_curvature(
            ax, hx5, hy5,
            "Scenario S5 — Enhanced Hybrid A*\n"
            "Kinematic Constraints + Dynamic Obstacle Avoidance",
            start_s5, goal_s5, grid_dyn,
            dynamic_obs=MOVING_OBS,
            cell_size=CELL_SIZE
        )

        # Annotate obstacle trajectory
        ax.annotate(
            'Obstacle trajectory\n(vy = 1.0 m/s)',
            xy=(MOVING_OBS[0]['x'], MOVING_OBS[0]['y']+3),
            xytext=(MOVING_OBS[0]['x']+3, MOVING_OBS[0]['y']+6),
            fontsize=8, color='#F39C12',
            arrowprops=dict(arrowstyle='->', color='#F39C12', lw=1.5)
        )

        plt.tight_layout()
        plt.savefig("figure_S5_dynamic.png", dpi=200, bbox_inches='tight')
        plt.close()
        print("  Saved: figure_S5_dynamic.png")

    # ── Curvature profile comparison plot ────────────────────────────────
    print("Generating curvature profile comparison...")
    grid_c       = create_maze_map()
    distance_map = compute_distance_map(grid_c)

    start_c = (2, 2); goal_c = (22, 22)
    start_hc = [start_c[0]*CELL_SIZE, start_c[1]*CELL_SIZE, 0.0]
    goal_hc  = [goal_c[0]*CELL_SIZE,  goal_c[1]*CELL_SIZE,  0.0]

    path_base_c, _ = astar(grid_c, start_c, goal_c)
    hybrid_c = hybrid_astar_planning(
        start_hc, goal_hc, grid_c,
        dynamic_obstacles=MOVING_OBS, dt=0.5
    )

    if path_base_c and hybrid_c:
        hxc, hyc, _, _ = hybrid_c

        base_curv = compute_curvature_profile(path_base_c)
        base_dist = [0.0]
        for i in range(1, len(path_base_c)):
            d = math.hypot(path_base_c[i][0]-path_base_c[i-1][0],
                           path_base_c[i][1]-path_base_c[i-1][1])
            base_dist.append(base_dist[-1]+d)

        hyb_path = list(zip(hxc, hyc))
        hyb_curv = compute_curvature_profile(hyb_path)
        hyb_dist = [0.0]
        for i in range(1, len(hxc)):
            d = math.hypot(hxc[i]-hxc[i-1], hyc[i]-hyc[i-1])
            hyb_dist.append(hyb_dist[-1]+d)

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=False)
        fig.suptitle('Curvature Profile Comparison — Standard A* vs Enhanced Hybrid A*',
                     fontsize=13, fontweight='bold')

        ax1.plot(base_dist, base_curv,
                 color='#E74C3C', linewidth=1.8,
                 label=f'Standard A* (κ_max={max(base_curv):.3f} m⁻¹)')
        ax1.fill_between(base_dist, base_curv,
                         alpha=0.2, color='#E74C3C')
        ax1.axhline(y=0.167, color='#2C3E50', linestyle='--',
                    linewidth=1.2, label='Vehicle kinematic limit (0.167 m⁻¹)')
        ax1.set_ylabel('Curvature κ (m⁻¹)', fontsize=10)
        ax1.set_title('Standard A*', fontsize=10)
        ax1.legend(fontsize=9); ax1.grid(True, alpha=0.3)

        ax2.plot(hyb_dist, hyb_curv,
                 color='#2ECC71', linewidth=1.8,
                 label=f'Enhanced Hybrid A* (κ_max={max(hyb_curv):.3f} m⁻¹)')
        ax2.fill_between(hyb_dist, hyb_curv,
                         alpha=0.2, color='#2ECC71')
        ax2.axhline(y=0.167, color='#2C3E50', linestyle='--',
                    linewidth=1.2, label='Vehicle kinematic limit (0.167 m⁻¹)')
        ax2.set_xlabel('Distance Along Path (m)', fontsize=10)
        ax2.set_ylabel('Curvature κ (m⁻¹)', fontsize=10)
        ax2.set_title('Enhanced Hybrid A*', fontsize=10)
        ax2.legend(fontsize=9); ax2.grid(True, alpha=0.3)

        plt.tight_layout()
        plt.savefig('figure_curvature_comparison.png',
                    dpi=200, bbox_inches='tight')
        plt.close()
        print("  Saved: figure_curvature_comparison.png")

    print("\nAll figures generated successfully!")
    print("Files:")
    print("  figure_S1.png")
    print("  figure_S2.png")
    print("  figure_S3.png")
    print("  figure_S4.png")
    print("  figure_S5_dynamic.png")
    print("  figure_curvature_comparison.png")


if __name__ == '__main__':
    main()
