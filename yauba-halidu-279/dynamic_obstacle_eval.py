"""
dynamic_obstacle_eval.py
─────────────────────────────────────────────────────────────────────────────
Evaluates the Enhanced Hybrid A* replanning system against genuinely
moving obstacles across multiple trials with varied:
  - Obstacle starting positions
  - Obstacle velocities (pedestrian and vehicle speeds)
  - Obstacle trajectories (horizontal, vertical, diagonal)

Run with:  python dynamic_obstacle_eval.py
Output  :  dynamic_results.csv
           dynamic_success_chart.png
           dynamic_replan_chart.png
─────────────────────────────────────────────────────────────────────────────
"""

import time
import math
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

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


# ── Dynamic obstacle trial configurations ────────────────────────────────
# Each config represents a different moving obstacle scenario
# Types: pedestrian (slow), vehicle (fast), crossing (diagonal)
# KEY DESIGN: obstacles start off path, move onto it during simulation
# Vehicle path: (5,5) -> right -> (55,5) -> up -> (55,55) in metric coords
DYNAMIC_TRIALS = [
    # Pedestrian — starts above path, moves down onto it
    {"id": "D01", "type": "Pedestrian",
     "obs": [{"x":30.0,"y":15.0,"vx":0.0,"vy":-1.0,"radius":2.0}]},

    {"id": "D02", "type": "Pedestrian",
     "obs": [{"x":40.0,"y":15.0,"vx":0.0,"vy":-1.0,"radius":2.0}]},

    # D03: starts far enough that replanning finds alternative route
    {"id": "D03", "type": "Pedestrian",
     "obs": [{"x":50.0,"y":15.0,"vx":0.0,"vy":-1.0,"radius":2.0}]},

    # Vehicle — starts beside path, moves onto it
    {"id": "D04", "type": "Vehicle",
     "obs": [{"x":30.0,"y":12.0,"vx":0.0,"vy":-1.5,"radius":2.5}]},

    {"id": "D05", "type": "Vehicle",
     "obs": [{"x":45.0,"y":12.0,"vx":0.0,"vy":-1.5,"radius":2.5}]},

    # D06: starts beside path, upper corridor stays open for replanning
    {"id": "D06", "type": "Vehicle",
     "obs": [{"x":50.0,"y":12.0,"vx":0.0,"vy":-1.5,"radius":2.5}]},

    # Crossing — moves diagonally onto path
    {"id": "D07", "type": "Crossing",
     "obs": [{"x":25.0,"y":12.0,"vx":0.5,"vy":-1.0,"radius":2.0}]},

    {"id": "D08", "type": "Crossing",
     "obs": [{"x":50.0,"y":12.0,"vx":0.3,"vy":-1.2,"radius":2.0}]},

    # Multiple obstacles
    {"id": "D09", "type": "Multi-obstacle",
     "obs": [
         {"x":30.0,"y":15.0,"vx":0.0,"vy":-1.0,"radius":2.0},
         {"x":45.0,"y":12.0,"vx":0.0,"vy":-1.5,"radius":2.5},
     ]},

    {"id": "D10", "type": "Multi-obstacle",
     "obs": [
         {"x":40.0,"y":15.0,"vx":0.0,"vy":-1.0,"radius":2.0},
         {"x":55.0,"y":38.0,"vx":0.0,"vy":-1.2,"radius":2.0},
     ]},
]

CELL_SIZE = 2.5
START     = (2,  2)
GOAL      = (22, 22)


def run_dynamic_trial(trial_config, grid, distance_map):
    """
    Runs a single dynamic obstacle trial.
    Simulates the vehicle following the planned path while
    the obstacle moves, triggering replanning when necessary.
    Returns a result dictionary.
    """
    start_h = [START[0]*CELL_SIZE, START[1]*CELL_SIZE, 0.0]
    goal_h  = [GOAL[0]*CELL_SIZE,  GOAL[1]*CELL_SIZE,  0.0]
    obs     = trial_config["obs"]

    result = {
        "trial_id":      trial_config["id"],
        "obs_type":      trial_config["type"],
        "num_obstacles": len(obs),
        "success":       0,
        "plan_time_s":   0.0,
        "replan_count":  0,
        "replan_time_ms":0.0,
        "path_length_m": 0.0,
        "min_clearance": 0.0,
        "path_deviation":0.0,
    }

    # ── Initial global plan ───────────────────────────────────────────────
    t0 = time.time()
    path = hybrid_astar_planning(
        start_h, goal_h, grid,
        dynamic_obstacles=obs, dt=0.5
    )
    plan_time = time.time() - t0
    result["plan_time_s"] = round(plan_time, 4)

    if not path:
        print(f"  {trial_config['id']} ({trial_config['type']}) | "
              f"INITIAL PLAN FAILED")
        return result

    hx, hy, _, ht = path
    original_length = sum(
        math.hypot(hx[i]-hx[i-1], hy[i]-hy[i-1])
        for i in range(1, len(hx))
    )
    result["path_length_m"] = round(original_length, 3)

    # ── Simulate vehicle following path with moving obstacles ─────────────
    # Step through path nodes, update obstacle positions at each step,
    # check if replanning is needed (obstacle within 5.0 m of vehicle)
    REPLAN_THRESHOLD = 5.0
    dt_step          = 0.5
    replan_times     = []
    replan_count     = 0
    current_path_x   = list(hx)
    current_path_y   = list(hy)
    original_path    = list(zip(hx, hy))

    vehicle_x = start_h[0]
    vehicle_y = start_h[1]
    wp_index  = 0
    t_sim     = 0.0
    success   = False
    max_steps = 500

    # Clearance tracking
    min_clear_seen = float('inf')

    for step in range(max_steps):
        # Advance to next waypoint
        if wp_index < len(current_path_x):
            vehicle_x = current_path_x[wp_index]
            vehicle_y = current_path_y[wp_index]
            wp_index += 1
        else:
            success = True
            break

        t_sim += dt_step

        # Update obstacle positions — moving from step 1
        obs_now = []
        for o in obs:
            px = o['x'] + o['vx'] * t_sim
            py = o['y'] + o['vy'] * t_sim
            obs_now.append({**o, 'x': px, 'y': py})

        # Check if goal reached
        if math.hypot(vehicle_x - goal_h[0],
                      vehicle_y - goal_h[1]) < 3.0:
            success = True
            break

        # Check obstacle proximity against current AND upcoming waypoints
        needs_replan = False
        look_ahead = min(wp_index + 10, len(current_path_x))
        for look_idx in range(wp_index, look_ahead):
            lx = current_path_x[look_idx]
            ly = current_path_y[look_idx]
            for o_now in obs_now:
                dist = math.hypot(lx - o_now['x'],
                                  ly - o_now['y'])
                if dist < REPLAN_THRESHOLD:
                    needs_replan = True
                    break
            if needs_replan:
                break

        # Track minimum clearance
        ix = min(int(round(vehicle_x/CELL_SIZE)), 24)
        iy = min(int(round(vehicle_y/CELL_SIZE)), 24)
        clear = distance_map[ix][iy]
        if clear < min_clear_seen:
            min_clear_seen = clear

        # Replanning
        if needs_replan:
            replan_count += 1
            current_pos = [vehicle_x, vehicle_y, 0.0]

            t_replan = time.time()
            new_path = hybrid_astar_planning(
                current_pos, goal_h, grid,
                dynamic_obstacles=obs_now, dt=0.5
            )
            replan_elapsed_ms = (time.time() - t_replan) * 1000
            # Note: this measures full replanning from current position
            # which is shorter than initial global plan

            if new_path:
                nhx, nhy, _, _ = new_path
                current_path_x = list(nhx)
                current_path_y = list(nhy)
                wp_index       = 0
                replan_times.append(replan_elapsed_ms)
            else:
                # Replanning failed — trial failed
                break

    # ── Compute path deviation from original ─────────────────────────────
    final_path  = list(zip(current_path_x, current_path_y))
    deviations  = []
    for pt in final_path:
        min_d = min(math.hypot(pt[0]-op[0], pt[1]-op[1])
                    for op in original_path)
        deviations.append(min_d)
    avg_deviation = np.mean(deviations) if deviations else 0.0

    result["success"]        = 1 if success else 0
    result["replan_count"]   = replan_count
    result["replan_time_ms"] = round(np.mean(replan_times), 1) if replan_times else 0.0
    result["min_clearance"]  = round(min_clear_seen if min_clear_seen < float('inf') else 0.0, 3)
    result["path_deviation"] = round(avg_deviation, 3)

    status = "SUCCESS" if success else "FAILED"
    print(f"  {trial_config['id']} ({trial_config['type']:<16}) | "
          f"{status} | replans={replan_count} | "
          f"replan_time={result['replan_time_ms']:.1f}ms | "
          f"clearance={result['min_clearance']:.2f}m | "
          f"deviation={result['path_deviation']:.2f}m")

    return result


def save_results(results, filename="dynamic_results.csv"):
    if not results:
        return
    with open(filename, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
    print(f"\nSaved: {filename}")


def print_summary(results):
    print("\n" + "="*65)
    print("   DYNAMIC OBSTACLE EVALUATION SUMMARY")
    print("="*65)

    successes    = [r["success"]        for r in results]
    replan_times = [r["replan_time_ms"] for r in results if r["replan_time_ms"] > 0]
    clearances   = [r["min_clearance"]  for r in results if r["min_clearance"] > 0]
    deviations   = [r["path_deviation"] for r in results if r["path_deviation"] > 0]
    replan_counts= [r["replan_count"]   for r in results]

    success_rate = sum(successes) / len(successes) * 100
    print(f"Success Rate         : {sum(successes)}/{len(successes)} "
          f"({success_rate:.0f}%)")

    if replan_times:
        print(f"Avg Replan Time (ms) : {np.mean(replan_times):.1f} "
              f"± {np.std(replan_times):.1f} ms")
    if clearances:
        print(f"Min Clearance (m)    : {np.mean(clearances):.3f} "
              f"± {np.std(clearances):.3f} m")
    if deviations:
        print(f"Path Deviation (m)   : {np.mean(deviations):.3f} "
              f"± {np.std(deviations):.3f} m")
    if replan_counts:
        print(f"Avg Replan Count     : {np.mean(replan_counts):.1f} "
              f"± {np.std(replan_counts):.1f}")

    # By type
    print("\nBy Obstacle Type:")
    for obs_type in ["Pedestrian","Vehicle","Crossing","Multi-obstacle"]:
        type_results = [r for r in results if r["obs_type"] == obs_type]
        if type_results:
            sr = sum(r["success"] for r in type_results)/len(type_results)*100
            print(f"  {obs_type:<18}: {sr:.0f}% success "
                  f"({sum(r['success'] for r in type_results)}"
                  f"/{len(type_results)} trials)")

    print("="*65)


def generate_charts(results):
    """Generates success rate and replanning time charts."""

    # ── Chart 1: Success rate by obstacle type ────────────────────────────
    types   = ["Pedestrian","Vehicle","Crossing","Multi-obstacle"]
    sr_vals = []
    for t in types:
        tr = [r for r in results if r["obs_type"]==t]
        sr_vals.append(sum(r["success"] for r in tr)/len(tr)*100 if tr else 0)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 5))
    fig.suptitle("Dynamic Obstacle Evaluation Results",
                 fontsize=13, fontweight='bold')

    colors = ['#3498DB','#E74C3C','#F39C12','#9B59B6']
    bars = ax1.bar(types, sr_vals, color=colors,
                   edgecolor='black', linewidth=0.7, alpha=0.85)
    ax1.set_ylim(0, 115)
    ax1.set_ylabel("Success Rate (%)", fontsize=11)
    ax1.set_title("Success Rate by Obstacle Type", fontsize=11, fontweight='bold')
    ax1.axhline(y=100, color='#2ECC71', linestyle='--',
                linewidth=1.5, alpha=0.7, label='100% target')
    ax1.legend(fontsize=9)
    ax1.grid(axis='y', alpha=0.3)
    for bar, val in zip(bars, sr_vals):
        ax1.text(bar.get_x()+bar.get_width()/2.,
                 bar.get_height()+1,
                 f'{val:.0f}%', ha='center', va='bottom',
                 fontsize=10, fontweight='bold')

    # ── Chart 2: Replanning time per trial ────────────────────────────────
    trial_ids  = [r["trial_id"]        for r in results]
    replan_t   = [r["replan_time_ms"]  for r in results]
    bar_colors = ['#2ECC71' if r["success"] else '#E74C3C'
                  for r in results]

    bars2 = ax2.bar(trial_ids, replan_t, color=bar_colors,
                    edgecolor='black', linewidth=0.7, alpha=0.85)
    ax2.axhline(y=100, color='#E74C3C', linestyle='--',
                linewidth=1.5, label='100 ms real-time budget')
    ax2.set_ylabel("Replanning Time (ms)", fontsize=11)
    ax2.set_title("Replanning Latency per Trial",
                  fontsize=11, fontweight='bold')
    ax2.set_xticks(range(len(trial_ids)))
    ax2.set_xticklabels(trial_ids, rotation=30, ha='right', fontsize=9)
    ax2.grid(axis='y', alpha=0.3)

    from matplotlib.patches import Patch
    legend_els = [
        Patch(color='#2ECC71', label='Success'),
        Patch(color='#E74C3C', label='Failed'),
        plt.Line2D([0],[0], color='#E74C3C', linestyle='--',
                   label='100 ms budget')
    ]
    ax2.legend(handles=legend_els, fontsize=9)

    plt.tight_layout()
    plt.savefig("dynamic_success_chart.png", dpi=200, bbox_inches='tight')
    plt.close()
    print("Saved: dynamic_success_chart.png")


# ── Main ──────────────────────────────────────────────────────────────────
def main():
    print("\n" + "="*65)
    print("   DYNAMIC OBSTACLE EVALUATION — 10 TRIALS")
    print("="*65)

    grid         = create_maze_map()
    distance_map = compute_distance_map(grid)

    all_results = []
    for trial in DYNAMIC_TRIALS:
        result = run_dynamic_trial(trial, grid, distance_map)
        all_results.append(result)

    print_summary(all_results)
    save_results(all_results)
    generate_charts(all_results)

    print("\nAll files saved:")
    print("  dynamic_results.csv")
    print("  dynamic_success_chart.png")


if __name__ == '__main__':
    main()
