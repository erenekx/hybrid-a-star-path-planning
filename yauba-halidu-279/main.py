import time
import math
import csv
import numpy as np
import matplotlib.pyplot as plt

# Safe import and deploy for CARLA
try:
    import carla as _carla
    CARLA_AVAILABLE = True
except ImportError:
    CARLA_AVAILABLE = False
    print("\n[!] CARLA library not found. Running in Algorithm-Only mode.")

from astar import astar, astar_with_penalty
from distance_map import compute_distance_map
from visualization import visualize, animate_path
from carla_client import CarlaBridge
from hybrid_astar import hybrid_astar_planning


def create_maze_map():
    """Original fixed maze map — used as base for all trials."""
    grid = np.zeros((25, 25))

    grid[0, :] = 1
    grid[-1, :] = 1
    grid[:, 0] = 1
    grid[:, -1] = 1

    grid[2:20, 5] = 1
    grid[5:23, 10] = 1
    grid[2:18, 15] = 1
    grid[10:24, 20] = 1

    grid[8, 5:15] = 1
    grid[15, 10:20] = 1
    grid[18, 3:12] = 1

    # Passages: 3 cells wide
    grid[9:12, 5] = 0
    grid[11:14, 10] = 0
    grid[5:8, 15] = 0
    grid[19:22, 20] = 0

    return grid


def create_variant_map(variant=0):
    """Creates obstacle layout variants for multi-trial testing."""
    grid = create_maze_map()

    if variant == 1:
        grid[3:7, 8] = 1
        grid[12:16, 12] = 1
    elif variant == 2:
        grid[6:10, 3] = 1
        grid[14:18, 18] = 1
        grid[3:6, 18] = 1
    elif variant == 3:
        grid[3:8, 12] = 1
        grid[16:20, 8] = 1
    elif variant == 4:
        grid[5:9, 17] = 1
        grid[12:15, 6] = 1
        grid[18:22, 12] = 1

    return grid


# 10 different start/goal pairs for multi-trial testing
TRIAL_CONFIGS = [
    {"start": (2, 2),   "goal": (22, 22), "variant": 0},
    {"start": (2, 22),  "goal": (22, 2),  "variant": 0},
    {"start": (2, 12),  "goal": (22, 12), "variant": 0},
    {"start": (2, 2),   "goal": (22, 12), "variant": 1},
    {"start": (2, 22),  "goal": (22, 12), "variant": 1},
    {"start": (2, 2),   "goal": (12, 22), "variant": 2},
    {"start": (12, 2),  "goal": (22, 22), "variant": 2},
    {"start": (2, 2),   "goal": (22, 22), "variant": 3},
    {"start": (2, 12),  "goal": (22, 2),  "variant": 3},
    {"start": (2, 2),   "goal": (22, 22), "variant": 4},
    {"start": (2, 22),  "goal": (22, 2),  "variant": 4},
    {"start": (2, 12),  "goal": (22, 22), "variant": 4},
]


def compute_metrics(path, distance_map):
    """Computes path length and minimum obstacle clearance."""
    if not path:
        return 0, 0

    length = sum(
        math.hypot(path[i][0] - path[i-1][0],
                   path[i][1] - path[i-1][1])
        for i in range(1, len(path))
    )

    min_dist = min(distance_map[x][y] for x, y in path)
    return length, min_dist


def compute_curvature(path):
    """Computes max curvature and total curvature variation along path."""
    if len(path) < 3:
        return 0.0, 0.0

    curvatures = []
    for i in range(1, len(path) - 1):
        x1, y1 = path[i-1]
        x2, y2 = path[i]
        x3, y3 = path[i+1]

        dx1 = x2 - x1
        dy1 = y2 - y1
        dx2 = x3 - x2
        dy2 = y3 - y2

        cross = dx1 * dy2 - dy1 * dx2
        norm1 = math.hypot(dx1, dy1)
        norm2 = math.hypot(dx2, dy2)

        if norm1 * norm2 < 1e-6:
            curvatures.append(0.0)
        else:
            kappa = 2 * abs(cross) / (norm1 * norm2 * math.hypot(dx1+dx2, dy1+dy2) + 1e-9)
            curvatures.append(kappa)

    if not curvatures:
        return 0.0, 0.0

    max_kappa = max(curvatures)
    total_variation = sum(abs(curvatures[i] - curvatures[i-1])
                          for i in range(1, len(curvatures)))

    return max_kappa, total_variation


def add_theta_to_path(path):
    new_path = []
    for i in range(len(path) - 1):
        x1, y1 = path[i]
        x2, y2 = path[i + 1]
        theta = math.atan2(x2 - x1, y2 - y1)
        new_path.append((x1, y1, theta))
    new_path.append((*path[-1], new_path[-1][2]))
    return new_path


def smooth_path_safe(path, factor=3):
    smooth = []
    for i in range(len(path) - 1):
        x1, y1, t1 = path[i]
        x2, y2, t2 = path[i + 1]
        for t in np.linspace(0, 1, factor):
            x = x1 + (x2 - x1) * t
            y = y1 + (y2 - y1) * t
            theta = t1 + (t2 - t1) * t
            smooth.append((x, y, theta))
    smooth.append(path[-1])
    return smooth


def apply_speed_control(path):
    new_path = []
    for i in range(1, len(path) - 1):
        x_prev, y_prev, _ = path[i - 1]
        x, y, theta = path[i]
        x_next, y_next, _ = path[i + 1]

        v1 = np.array([x - x_prev, y - y_prev])
        v2 = np.array([x_next - x, y_next - y])

        if np.linalg.norm(v1) == 0 or np.linalg.norm(v2) == 0:
            angle = 0
        else:
            cos_angle = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))
            angle = np.arccos(np.clip(cos_angle, -1, 1))

        new_path.append((x, y, theta, angle))

    new_path.insert(0, (*path[0], 0))
    new_path.append((*path[-1], 0))
    return new_path


def run_single_trial(trial_num, config, save_plots=False):
    """
    Runs one complete trial: Baseline A*, Penalty A*, and Hybrid A*.
    Returns a dictionary of all metrics for this trial.
    """
    start = config["start"]
    goal = config["goal"]
    grid = create_variant_map(config["variant"])
    distance_map = compute_distance_map(grid)

    print(f"\n--- Trial {trial_num+1} | Start: {start} | Goal: {goal} | Variant: {config['variant']} ---")

    result = {
        "trial": trial_num + 1,
        "start": str(start),
        "goal": str(goal),
        "variant": config["variant"],
    }

    # ── Baseline A* ──────────────────────────────────────────────────────
    t0 = time.time()
    path_baseline, nodes_baseline = astar(grid, start, goal)
    t_baseline = time.time() - t0

    if path_baseline:
        length_base, clear_base = compute_metrics(path_baseline, distance_map)
        kappa_base, tv_base = compute_curvature(path_baseline)
        result.update({
            "baseline_time": round(t_baseline, 4),
            "baseline_nodes": nodes_baseline,
            "baseline_length": round(length_base, 3),
            "baseline_clearance": round(clear_base, 3),
            "baseline_kappa": round(kappa_base, 4),
            "baseline_tv": round(tv_base, 4),
            "baseline_success": 1,
        })
        print(f"  Baseline A* | Time: {t_baseline:.4f}s | Nodes: {nodes_baseline} | "
              f"Length: {length_base:.2f}m | Clearance: {clear_base:.2f}m")
    else:
        result.update({
            "baseline_time": t_baseline, "baseline_nodes": 0,
            "baseline_length": 0, "baseline_clearance": 0,
            "baseline_kappa": 0, "baseline_tv": 0, "baseline_success": 0,
        })
        print(f"  Baseline A* | FAILED")

    # ── Penalty A* (Voronoi-guided) ───────────────────────────────────────
    t1 = time.time()
    path_penalty, nodes_penalty = astar_with_penalty(grid, start, goal, distance_map, lambda_weight=15)
    t_penalty = time.time() - t1

    if path_penalty:
        length_pen, clear_pen = compute_metrics(path_penalty, distance_map)
        kappa_pen, tv_pen = compute_curvature(path_penalty)
        result.update({
            "penalty_time": round(t_penalty, 4),
            "penalty_nodes": nodes_penalty,
            "penalty_length": round(length_pen, 3),
            "penalty_clearance": round(clear_pen, 3),
            "penalty_kappa": round(kappa_pen, 4),
            "penalty_tv": round(tv_pen, 4),
            "penalty_success": 1,
        })
        print(f"  Penalty A*  | Time: {t_penalty:.4f}s | Nodes: {nodes_penalty} | "
              f"Length: {length_pen:.2f}m | Clearance: {clear_pen:.2f}m")
    else:
        result.update({
            "penalty_time": t_penalty, "penalty_nodes": 0,
            "penalty_length": 0, "penalty_clearance": 0,
            "penalty_kappa": 0, "penalty_tv": 0, "penalty_success": 0,
        })
        print(f"  Penalty A*  | FAILED")

    # ── Hybrid A* ─────────────────────────────────────────────────────────
    CELL_SIZE = 2.5
    start_hybrid = [start[0] * CELL_SIZE, start[1] * CELL_SIZE, 0.0]
    goal_hybrid  = [goal[0] * CELL_SIZE,  goal[1] * CELL_SIZE,  0.0]

    moving_objects = [{
        'x': 25.0, 'y': 15.0,
        'vx': 0.0, 'vy': 1.0,
        'radius': 1.5
    }]

    t2 = time.time()
    hybrid_path = hybrid_astar_planning(
        start_hybrid, goal_hybrid, grid,
        dynamic_obstacles=moving_objects, dt=0.5
    )
    t_hybrid = time.time() - t2

    if hybrid_path:
        hx, hy, hyaw, ht = hybrid_path
        hybrid_length = sum(
            math.hypot(hx[i]-hx[i-1], hy[i]-hy[i-1])
            for i in range(1, len(hx))
        )
        hybrid_clear = min(
            distance_map[min(int(round(hx[i]/CELL_SIZE)), 24)][min(int(round(hy[i]/CELL_SIZE)), 24)]
            for i in range(len(hx))
        )
        # Compute curvature for hybrid path
        hybrid_path_2d = [(hx[i], hy[i]) for i in range(len(hx))]
        hybrid_kappa, hybrid_tv = compute_curvature(hybrid_path_2d)

        result.update({
            "hybrid_time": round(t_hybrid, 4),
            "hybrid_nodes": len(hx),
            "hybrid_length": round(hybrid_length, 3),
            "hybrid_clearance": round(hybrid_clear, 3),
            "hybrid_kappa": round(hybrid_kappa, 4),
            "hybrid_tv": round(hybrid_tv, 4),
            "hybrid_success": 1,
        })
        print(f"  Hybrid A*   | Time: {t_hybrid:.4f}s | Nodes: {len(hx)} | "
              f"Length: {hybrid_length:.2f}m | Clearance: {hybrid_clear:.2f}m")

        # Save plot for first trial only (or if save_plots=True)
        if save_plots:
            plt.figure(figsize=(10, 10))
            plt.imshow(grid.T, cmap='Greys', origin='lower',
                       extent=[0, grid.shape[0]*CELL_SIZE, 0, grid.shape[1]*CELL_SIZE])
            plt.plot(hx, hy, "-r", linewidth=2, label="Hybrid A* Path")
            plt.scatter(start_hybrid[0], start_hybrid[1], c='g', s=100, label="Start")
            plt.scatter(goal_hybrid[0],  goal_hybrid[1],  c='b', s=100, label="Goal")
            plt.scatter(moving_objects[0]['x'], moving_objects[0]['y'],
                        c='orange', marker='X', s=150, label="Dynamic Obstacle")
            plt.title(f"Trial {trial_num+1} — Hybrid A* (Kinematic + Dynamic Obstacle Avoidance)")
            plt.legend()
            plt.grid(True, alpha=0.3)
            plt.savefig(f"trial_{trial_num+1}_hybrid_path.png", dpi=150, bbox_inches='tight')
            plt.close()
            print(f"  Plot saved: trial_{trial_num+1}_hybrid_path.png")
    else:
        result.update({
            "hybrid_time": t_hybrid, "hybrid_nodes": 0,
            "hybrid_length": 0, "hybrid_clearance": 0,
            "hybrid_kappa": 0, "hybrid_tv": 0,
            "hybrid_success": 0,
        })
        print(f"  Hybrid A*   | FAILED")

    return result


def save_results_csv(all_results, filename="trial_results.csv"):
    """Saves all trial results to a CSV file."""
    if not all_results:
        return

    keys = all_results[0].keys()
    with open(filename, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(all_results)

    print(f"\nResults saved to: {filename}")


def print_summary(all_results):
    """Prints mean ± std summary for all metrics across all trials."""
    print("\n" + "="*60)
    print("   MULTI-TRIAL PERFORMANCE SUMMARY")
    print("="*60)

    def stats(values):
        values = [v for v in values if v > 0]
        if not values:
            return 0, 0
        return np.mean(values), np.std(values)

    # Hybrid A* metrics
    hybrid_times     = [r["hybrid_time"]      for r in all_results]
    hybrid_lengths   = [r["hybrid_length"]    for r in all_results]
    hybrid_clear     = [r["hybrid_clearance"] for r in all_results]
    hybrid_nodes     = [r["hybrid_nodes"]     for r in all_results]
    hybrid_successes = [r["hybrid_success"]   for r in all_results]

    # Baseline metrics
    base_times  = [r["baseline_time"]      for r in all_results]
    base_clear  = [r["baseline_clearance"] for r in all_results]
    base_nodes  = [r["baseline_nodes"]     for r in all_results]

    m, s = stats(hybrid_times)
    print(f"\nHybrid A* Execution Time : {m:.4f} ± {s:.4f} s")
    m, s = stats(hybrid_lengths)
    print(f"Hybrid A* Path Length    : {m:.3f} ± {s:.3f} m")
    m, s = stats(hybrid_clear)
    print(f"Hybrid A* Min Clearance  : {m:.3f} ± {s:.3f} m")
    m, s = stats(hybrid_nodes)
    print(f"Hybrid A* Nodes Expanded : {m:.1f} ± {s:.1f}")

    hybrid_kappas = [r["hybrid_kappa"] for r in all_results]
    hybrid_tvs    = [r["hybrid_tv"]    for r in all_results]
    m, s = stats(hybrid_kappas)
    print(f"Hybrid A* Max Curvature  : {m:.4f} ± {s:.4f} m⁻¹")
    m, s = stats(hybrid_tvs)
    print(f"Hybrid A* Curvature Var. : {m:.4f} ± {s:.4f}")

    success_rate = sum(hybrid_successes) / len(hybrid_successes) * 100
    print(f"Hybrid A* Success Rate   : {success_rate:.1f}%")

    m, s = stats(base_times)
    print(f"\nBaseline A* Exec Time    : {m:.4f} ± {s:.4f} s")
    m, s = stats(base_clear)
    print(f"Baseline A* Min Clearance: {m:.3f} ± {s:.3f} m")
    m, s = stats(base_nodes)
    print(f"Baseline A* Nodes        : {m:.1f} ± {s:.1f}")

    # Node reduction
    reductions = []
    for r in all_results:
        if r["baseline_nodes"] > 0 and r["hybrid_nodes"] > 0:
            red = (r["baseline_nodes"] - r["hybrid_nodes"]) / r["baseline_nodes"] * 100
            reductions.append(red)
    if reductions:
        print(f"\nNode Reduction (Hybrid vs Baseline): {np.mean(reductions):.1f}% ± {np.std(reductions):.1f}%")

    # Clearance improvement
    improvements = []
    for r in all_results:
        if r["baseline_clearance"] > 0 and r["hybrid_clearance"] > 0:
            imp = ((r["hybrid_clearance"] - r["baseline_clearance"]) / r["baseline_clearance"]) * 100
            improvements.append(imp)
    if improvements:
        print(f"Clearance Improvement    : +{np.mean(improvements):.1f}% ± {np.std(improvements):.1f}%")

    print("="*60)


# ─────────────────── MAIN ────────────────────────────────────────────────
def main():
    print("\n" + "="*60)
    print("   HYBRID A* MULTI-TRIAL EVALUATION")
    print(f"   Running {len(TRIAL_CONFIGS)} trials...")
    print("="*60)

    all_results = []
    total_start = time.time()

    for i, config in enumerate(TRIAL_CONFIGS):
        # Save plots for trial 0 (original scenario) only
        save_plots = (i == 0)
        result = run_single_trial(i, config, save_plots=save_plots)
        all_results.append(result)

    total_time = time.time() - total_start
    print(f"\nAll {len(TRIAL_CONFIGS)} trials completed in {total_time:.2f} seconds.")

    # Print summary statistics
    print_summary(all_results)

    # Save all results to CSV
    save_results_csv(all_results, "trial_results.csv")

    # Original single-run visualisation for first trial (Baseline A*)
    print("\n--- Generating visualisation for Trial 1 ---")
    grid = create_variant_map(0)
    distance_map = compute_distance_map(grid)
    start_pos = TRIAL_CONFIGS[0]["start"]
    goal_pos  = TRIAL_CONFIGS[0]["goal"]

    path_baseline, nodes_baseline = astar(grid, start_pos, goal_pos)
    print(f"Baseline A* Expanded Nodes: {nodes_baseline}")
    visualize(grid, path_baseline, start_pos, goal_pos, title="Baseline A*")

    print("\n--- Animating Baseline Path ---")
    animate_path(grid, path_baseline, start_pos, goal_pos)

    # CARLA integration (original, unchanged)
    CELL_SIZE = 2.5
    start_hybrid = [start_pos[0] * CELL_SIZE, start_pos[1] * CELL_SIZE, 0.0]
    goal_hybrid  = [goal_pos[0]  * CELL_SIZE, goal_pos[1]  * CELL_SIZE, 0.0]
    moving_objects = [{'x': 25.0, 'y': 15.0, 'vx': 0.0, 'vy': 1.0, 'radius': 1.5}]

    hybrid_path = hybrid_astar_planning(
        start_hybrid, goal_hybrid, grid,
        dynamic_obstacles=moving_objects, dt=0.5
    )

    if hybrid_path:
        hx, hy, hyaw, ht = hybrid_path
        print(f"Hybrid Path found! Nodes: {len(hx)}")

        plt.figure(figsize=(10, 10))
        plt.imshow(grid.T, cmap='Greys', origin='lower',
                   extent=[0, grid.shape[0]*CELL_SIZE, 0, grid.shape[1]*CELL_SIZE])
        plt.plot(hx, hy, "-r", linewidth=2, label="Hybrid A* Path")
        plt.scatter(start_hybrid[0], start_hybrid[1], c='g', s=100, label="Start")
        plt.scatter(goal_hybrid[0],  goal_hybrid[1],  c='b', s=100, label="Goal")
        plt.scatter(moving_objects[0]['x'], moving_objects[0]['y'],
                    c='orange', marker='X', s=150, label="Dynamic Obstacle (Start)")
        plt.title("Hybrid A* (Kinematic + Dynamic Obstacle Avoidance)")
        plt.legend()
        plt.grid(True, alpha=0.3)
        plt.show()

        if CARLA_AVAILABLE:
            print("\n--- Initializing CARLA 3D Environment ---")
            START_LOCATION = _carla.Location(x=0.0, y=0.0, z=0.0)
            ROUTE_DISTANCE = 200.0
            bridge = CarlaBridge(cell_size=CELL_SIZE)
            if bridge.connect():
                route_wps = bridge.get_road_route(
                    start_location=START_LOCATION,
                    total_distance=ROUTE_DISTANCE,
                    step=2.0
                )
                if route_wps:
                    bridge.build_road_corridor(
                        route_waypoints=route_wps,
                        cone_spacing=3.5,
                        cone_offset=4.5
                    )
                    bridge.spawn_vehicle_on_road(START_LOCATION)
                    bridge.drive_waypoints(route_wps, arrival_threshold=3.0)
                import time as _time
                _time.sleep(5)
                bridge.cleanup()
    else:
        print("CRITICAL: Hybrid A* could not find a path.")


if __name__ == '__main__':
    main()
