# Required library imports
import csv
import math
from collections import defaultdict
import networkx as nx
import sys
from mip import Model, BINARY, CONTINUOUS, INTEGER, xsum, OptimizationStatus
import mip
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import matplotlib.cm as cm
import numpy as np
import argparse

def Load_nodes_from_csv(file_name):
    """Load 3D target node coordinates (x, y, z) from a CSV file, skipping the header."""
    Nodes = {}
    with open(file_name, newline='') as csvfile:
        reader = csv.reader(csvfile)
        next(reader)
        for i, row in enumerate(reader):
            x, y, z = map(float, row[:3])
            Nodes[i] = (x, y, z)
    return Nodes

#the following function is commented out because it requires user input, which is not suitable for automated execution. Instead, the Add_base_candidates function generates candidate base nodes automatically based on the point cloud geometry.
# def Add_base_candidates(Nodes):
#     """Prompt the user for 2D grid bounds and altitude, adding candidate base nodes to Nodes."""
#     try:
#         x_min = int(input("Enter minimum x:\n- for Building 1 enter -8\n- for Building 2 enter -10\n"))
#         x_max = int(input("Enter maximum x:\n- for Building 1 enter 5\n- for Building 2 enter 10\n"))
#         y_min = int(input("Enter minimum y:\n- for Building 1 enter -17\n- for Building 2 enter -31\n"))
#         y_max = int(input("Enter maximum y:\n- for Building 1 enter -15\n- for Building 2 enter -30\n"))
#         z_val = int(input("Enter z value:\n- for Building 1 enter 0\n- for Building 2 enter 0:\n"))
#     except ValueError:
#         print("Error: you must enter integer numbers.")
#         return Nodes, []

#     if x_min > x_max or y_min > y_max:
#         print("Error: invalid range (min > max).")
#         return Nodes, []

#     max_id = max(Nodes.keys()) if Nodes else 0
#     new_id = max_id + 1
#     candidates = []

#     for x in range(x_min, x_max + 1):
#         for y in range(y_min, y_max + 1):
#             Nodes[new_id] = (x, y, z_val)
#             candidates.append(new_id)
#             new_id += 1

#     return Nodes, candidates

def Add_base_candidates(Nodes, z_val=0):
    """Automatically generate a 2D grid of candidate base nodes in front of the target point cloud."""
    xs = [coord[0] for coord in Nodes.values()]
    ys = [coord[1] for coord in Nodes.values()]

    x_min = math.floor(min(xs))
    x_max = math.ceil(max(xs))
    y_min = math.floor(min(ys)) - 4
    y_max = math.floor(min(ys)) - 2

    max_id = max(Nodes.keys()) if Nodes else 0
    new_id = max_id + 1
    candidates = []

    for x in range(x_min, x_max + 1):
        for y in range(y_min, y_max + 1):
            Nodes[new_id] = (x, y, z_val)
            candidates.append(new_id)
            new_id += 1

    print(f"Generated {len(candidates)} candidate bases in x=[{x_min}, {x_max}], y=[{y_min}, {y_max}], z={z_val}")
    return Nodes, candidates


def batteria_conversione():
    """Prompt the user for battery capacity in Wh and convert it to Joules (1 Wh = 3600 J)."""
    print("Battery Capacity Input")
    print("----------------------------")
    print("Important note:")
    print("- For Building 1 enter 1 W·h")
    print("- For Building 2 enter 6 W·h")
    print("----------------------------")

    while True:
        try:
            capacita_wh = float(input("Enter battery capacity in W·h: "))
            if capacita_wh <= 0:
                print("Error: Capacity must be a positive number.")
                continue
            break
        except ValueError:
            print("Error: Enter a valid number.")

    # Convert from W·h to J (1 W·h = 3600 J)
    capacita_j = capacita_wh * 3600

    print("\nConversion result:")
    print(f"{capacita_wh} W·h corresponds to {capacita_j:,} J")
    print("(1 W·h = 3600 J)")
    return capacita_j


def Travel_time(dx, dy, dz):
    """Compute asymmetric travel time [s] as the max between horizontal and vertical traversal times."""
    speed_up = 1
    speed_down = 2
    speed_horiz = 1.5
    speed_vert = speed_down if dz < 0 else speed_up
    dist_horiz = math.sqrt(dx**2 + dy**2)
    return max(dist_horiz / speed_horiz, abs(dz) / speed_vert)


def Energy_cost(dx, dy, dz):
    """Compute asymmetric energy cost [J] combining horizontal and climb/descent vertical consumption."""
    horiz_dist = math.sqrt(dx**2 + dy**2)
    vertical_energy = 0
    if dz > 0:
        vertical_energy = abs(dz) * 50
    elif dz < 0:
        vertical_energy = abs(dz) * 5
    horizontal_energy = horiz_dist * 10
    return vertical_energy + horizontal_energy


def Connection(dx, dy, dz):
    """Check whether two normal nodes are close enough and aligned to form a valid graph edge."""
    distance = math.sqrt(dx**2 + dy**2 + dz**2)
    close_axes = sum([abs(dx) <= 0.5, abs(dy) <= 0.5, abs(dz) <= 0.5])
    return (distance <= 4 or (distance <= 11 and close_axes >= 2))


def Find_attack_nodes(Nodes):
    """Automatically compute the y-coordinate threshold for entry/attack nodes from point cloud geometry."""
    ys = [coord[1] for coord in Nodes.values()]
    y_min, y_max = min(ys), max(ys)
    y_constr = y_min + 0.25 * (y_max - y_min)
    print(f"Auto-computed attack node threshold: y <= {y_constr:.2f}")
    return y_constr


def Running_time():
    """Prompt the user for the MILP solver maximum execution time in seconds."""
    print("\n\n\n\nEnter maximum run time (recommended 200 s), enter 0 for no limit.\n")
    time = float(input("\nRunning time: "))
    return time


def Generate_all_edges(Nodes, base_candidates, y_constr):
    """Build the directed edge dictionary mapping (i, j) -> (travel_time, energy_cost)."""
    Edges = {}
    node_ids = set(Nodes.keys())
    base_set = set(base_candidates)
    normal_nodes = node_ids - base_set

    # Edges between normal nodes satisfying the connection condition
    for i in normal_nodes:
        for j in normal_nodes:
            if i == j:
                continue
            xi, yi, zi = Nodes[i]
            xj, yj, zj = Nodes[j]
            dx, dy, dz = xi - xj, yi - yj, zi - zj

            if Connection(dx, dy, dz):
                t = Travel_time(dx, dy, dz)
                e = Energy_cost(dx, dy, dz)
                Edges[(i, j)] = (t, e)

    # Edges between candidate bases and attack nodes (y <= y_constr)
    for base in base_candidates:
        xb, yb, zb = Nodes[base]

        for i in normal_nodes:
            x, y, z = Nodes[i]
            if y <= y_constr:
                dx, dy, dz = xb - x, yb - y, zb - z

                # base -> node
                t1 = Travel_time(dx, dy, dz)
                e1 = Energy_cost(dx, dy, dz)
                Edges[(base, i)] = (t1, e1)

                # node -> base
                t2 = Travel_time(-dx, -dy, -dz)
                e2 = Energy_cost(-dx, -dy, -dz)
                Edges[(i, base)] = (t2, e2)

    return Edges


def Build_path(active_arches, start):
    """Reconstruct an ordered node sequence from active tour arcs, renaming the start base to 0."""
    graph = defaultdict(list)
    for i, j in active_arches:
        graph[i].append(j)
    path = [start]
    stack = [start]
    while stack:
        current_node = stack[-1]
        if graph[current_node]:
            next_ = graph[current_node].pop(0)
            stack.append(next_)
        else:
            path.append(stack.pop())
    path = path[::-1]
    # Remove trailing duplicate start node if present
    if len(path) >= 2 and path[-1] == path[-2]:
        path = path[:-1]
    # Rename base node as 0
    renamed_path = [0 if node == start else node for node in path]
    return renamed_path


def Find_solution_multitour(Nodes, Edges, battery_capacity_joule, Running_time, base_candidates_tuple):
    """Formulate and solve the multi-tour 3D routing and base selection MILP problem."""
    nodes = list(Nodes.keys())
    N = len(nodes)
    U = len(Edges) * 2  # Big-M upper bound used for flow constraints

    # Upper bound on maximum number of trips
    num_trips = max(1, (N - 1) // 8)

    # Model initialization
    m = mip.Model(solver_name="CBC")

    # --------------- DECISION VARIABLES ---------------------------------------

    # VARIABLE 1: binary variable x for each arc (i, j) and trip k
    x = {
        (i, j, k): m.add_var(var_type=BINARY, name=f"x_{i}_{j}_{k}")
        for k in range(num_trips)
        for (i, j) in Edges
    }

    base_candidate_ids = base_candidates_tuple

    # VARIABLE 2: binary variable indicating whether candidate node is selected as base
    b = {
        base: m.add_var(var_type=BINARY, name=f"base_{base}")
        for base in base_candidate_ids
    }

    # VARIABLE 3: integer flow variable f for each arc and tour k (subtour elimination & connectivity)
    f = {
        (i, j, k): m.add_var(var_type=INTEGER, lb=0, ub=N - 1, name=f"f_{i}_{j}_{k}")
        for k in range(num_trips)
        for (i, j) in Edges
    }

    # VARIABLE 4: binary variable indicating whether trip k is active
    z = {
        k: m.add_var(var_type=BINARY, name=f"z_{k}")
        for k in range(num_trips)
    }

    # ------------------- CONSTRAINTS ------------------------------------------

    # CONSTRAINT 1: Select exactly one base
    m.add_constr(
        xsum(b_var for b_var in b.values()) == 1,
        name="una_sola_base"
    )

    # CONSTRAINT 2: Arcs incident to a base can only be used if that base is selected
    for k in range(num_trips):
        for base in base_candidate_ids:
            b_var = b[base]
            for (u, v) in Edges:
                var = x.get((u, v, k))
                if var is not None:
                    if u == base or v == base:
                        m.add_constr(
                            var <= b_var,
                            name=f"base_arc_{u}_{v}_{k}"
                        )

    # CONSTRAINT 3: At most one outgoing and one incoming arc at the base per active trip
    for k in range(num_trips):
        m.add_constr(
            xsum(x[(base, j, k)] for base in base_candidate_ids for j in Nodes if (base, j) in Edges)
            <= z[k],
            name=f"start_from_base_tour_{k}"
        )
        m.add_constr(
            xsum(x[(j, base, k)] for base in base_candidate_ids for j in Nodes if (j, base) in Edges)
            <= z[k],
            name=f"end_at_base_tour_{k}"
        )

    # CONSTRAINT 4: Every non-base node must be visited at least once
    for i in Nodes:
        if i not in base_candidate_ids:
            m.add_constr(
                xsum(x[(i, j, k)] for k in range(num_trips) for j in Nodes if (i, j) in Edges) >= 1,
                name=f"visit_node_at_least_once_{i}"
            )

    # CONSTRAINT 5: Link active arcs to trip activation variable z[k]
    for k in range(num_trips):
        for (i, j) in Edges:
            m.add_constr(
                x[(i, j, k)] <= z[k],
                name=f"link_arc_to_trip_active_k{k}_arc_{i}_{j}"
            )

    # CONSTRAINT 6: Flow conservation (in-degree equals out-degree) at non-base nodes
    for k in range(num_trips):
        for i in Nodes:
            if i not in base_candidate_ids:
                m.add_constr(
                    xsum(x[(i, j, k)] for j in Nodes if (i, j) in Edges) ==
                    xsum(x[(j, i, k)] for j in Nodes if (j, i) in Edges),
                    name=f"arc_in_node_{i}_equal_arc_out_trip_{k}"
                )

    # CONSTRAINT 7: Per-tour battery energy limit
    for k in range(num_trips):
        m.add_constr(
            xsum(Edges[(i, j)][1] * x[(i, j, k)] for (i, j) in Edges) <= battery_capacity_joule,
            name=f"energy_limit_trip_{k}"
        )

    # CONSTRAINT 8: Commodity flow balance on arcs
    for k in range(num_trips):
        for j in Nodes:
            if j not in base_candidate_ids:
                m.add_constr(
                    xsum(f[(i, j, k)] for i in Nodes if (i, j) in Edges) +
                    xsum(x[(i, j, k)] for i in Nodes if (i, j) in Edges) ==
                    xsum(f[(j, l, k)] for l in Nodes if (j, l) in Edges),
                    name=f"Flow_balance{Nodes[j]}_viaggio_{k}"
                )

    # CONSTRAINT 9: Couple flow variables to active arcs
    for (i, j) in Edges:
        for k in range(num_trips):
            m.add_constr(
                f[(i, j, k)] <= U * x[i, j, k],
                name=f"Link_flow_{Nodes[i]}_{Nodes[j]}_viaggio_{k}"
            )

    # ----------- OBJECTIVE FUNCTION -------------------------------------------

    m.objective = mip.minimize(
        xsum(
            Edges[(i, j)][0] * x[(i, j, k)]
            for k in range(num_trips)
            for (i, j) in Edges
        )
    )

    print("\nOptimization running...")
    status = m.optimize(max_seconds=Running_time)
    print(f"\nTimeout set to {Running_time}s, solver finished with status {status}")

    chosen_base = None
    if status in [OptimizationStatus.OPTIMAL, OptimizationStatus.FEASIBLE]:
        chosen_base = next(
            base for base, b_var in b.items()
            if b_var.x is not None and b_var.x >= 0.99
        )
        print(f"Selected base node ID: {chosen_base}")

    used_trip_count = 0
    active_arcs = []

    for k in range(num_trips):
        active_arcs_k = []
        for (i, j), _ in Edges.items():
            var = x.get((i, j, k))
            if var is not None and var.x is not None and var.x >= 0.99:
                active_arcs_k.append((i, j))

        if active_arcs_k:
            used_trip_count += 1
            print(f"Trip {used_trip_count}:")
            for (i, j) in active_arcs_k:
                print(f"  {i} -> {j}")

            path = Build_path(active_arcs_k, start=chosen_base)
            print(f"  Reconstructed path: {'-'.join(map(str, path))}")

            active_arcs.append(active_arcs_k)

    print(f"\nTotal estimated mission time: {m.objective_value:.2f} s")
    return status, active_arcs, chosen_base


def plot_tour(Nodes, active_arcs, chosen_base):
    """Render a combined 3D plot displaying all active tours and the selected base station."""
    fig = plt.figure(figsize=(14, 12))
    ax = fig.add_subplot(111, projection='3d')

    num_trips = len(active_arcs)
    color_map = cm.get_cmap('tab20', num_trips) if num_trips <= 20 else cm.get_cmap('gist_rainbow', num_trips)

    # 1. Plot normal nodes and selected base
    normal_nodes = []
    base_node = []

    for node_id, coord in Nodes.items():
        if node_id == chosen_base:
            base_node.append(coord)
        else:
            normal_nodes.append(coord)

    if normal_nodes:
        xs, ys, zs = zip(*normal_nodes)
        ax.scatter(xs, ys, zs, c='gray', s=30, alpha=0.7, label='Nodes')

    # 2. Plot selected base
    if base_node:
        xb, yb, zb = zip(*base_node)
        ax.scatter(xb, yb, zb, c='red', s=200, marker='*', label='Selected Base')

    # 3. Plot arcs for each trip
    for trip_idx, arcs in enumerate(active_arcs):
        color = color_map(trip_idx)
        for (i, j) in arcs:
            if i in Nodes and j in Nodes:
                xi, yi, zi = Nodes[i]
                xj, yj, zj = Nodes[j]

                linewidth = 3 if trip_idx == 0 else 2
                ax.plot(
                    [xi, xj], [yi, yj], [zi, zj],
                    color=color,
                    linewidth=linewidth,
                    label=f'Trip {trip_idx + 1}' if trip_idx == 0 else ""
                )

    # 4. Labels and custom legend
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title(f'Multi-Tour Paths - Selected Base: {chosen_base}', fontsize=14, fontweight='bold')

    from matplotlib.lines import Line2D
    legend_elements = [
        Line2D([0], [0], color=color_map(i), lw=2, label=f'Trip {i + 1}')
        for i in range(num_trips)
    ]
    legend_elements.append(
        Line2D([0], [0], marker='*', color='red', lw=0, markersize=10, label='Selected Base')
    )

    ax.legend(handles=legend_elements, loc='upper left', bbox_to_anchor=(1.05, 1))

    plt.tight_layout()
    plt.show()


def plot_active_arcs_3d_grid(Nodes, active_arcs):
    """Plot each individual tour in a 3D subplot grid with distinct colors."""
    from matplotlib import pyplot as plt
    from matplotlib import cm
    import math

    num_trips = len(active_arcs)
    color_map = cm.get_cmap('tab10', 10)

    cols = 3
    rows = math.ceil(num_trips / cols)

    fig = plt.figure(figsize=(cols * 6, rows * 5))

    for trip_idx, arcs in enumerate(active_arcs):
        ax = fig.add_subplot(rows, cols, trip_idx + 1, projection='3d')
        color = color_map(trip_idx % 10)

        for (i, j) in arcs:
            if i in Nodes and j in Nodes:
                x = [Nodes[i][0], Nodes[j][0]]
                y = [Nodes[i][1], Nodes[j][1]]
                z = [Nodes[i][2], Nodes[j][2]]
                ax.plot(x, y, z, color=color, linewidth=2, alpha=0.8)

        xs, ys, zs = zip(*Nodes.values())
        ax.scatter(xs, ys, zs, c='gray', s=20, alpha=0.3, label='Nodes')

        used_nodes = set()
        for (i, j) in arcs:
            used_nodes.add(i)
            used_nodes.add(j)

        if used_nodes:
            xn, yn, zn = zip(*[Nodes[n] for n in used_nodes])
            ax.scatter(xn, yn, zn, c='red', s=40, label='Active Nodes')

        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.set_title(f'Trip {trip_idx + 1}')
        ax.legend()

    plt.tight_layout()
    plt.show()


def main():
    """Run the end-to-end 3D multi-tour graph generation, MILP optimization, and visualization workflow."""
    parser = argparse.ArgumentParser(description="3D Multi-Tour Inspection Routing & Base Location Optimization")
    parser.add_argument("csv_file", help="Path to the input CSV file containing target coordinates (x,y,z)")
    parser.add_argument("--battery", type=float, default=6.0, help="Battery capacity per tour in Wh (default: 6.0)")
    parser.add_argument("--time", type=float, default=200.0, help="Solver time limit in seconds (default: 200.0)")
    args = parser.parse_args()

    # 1) Load nodes from CSV and build 3D graph automatically
    Nodes = Load_nodes_from_csv(args.csv_file)
    y_constr = Find_attack_nodes(Nodes)
    Nodes, base_ids = Add_base_candidates(Nodes)
    Edges = Generate_all_edges(Nodes, base_ids, y_constr)

    # 2) Problem parameters & MILP optimization
    battery_capacity_joule = batteria_conversione(args.battery)
    status, active_arcs, chosen_base = Find_solution_multitour(
        Nodes=Nodes,
        Edges=Edges,
        battery_capacity_joule=battery_capacity_joule,
        Running_time=args.time,
        base_candidates_tuple=base_ids,
    )

    print(f"\nFinal optimization status: {status}")

    plot_tour(Nodes, active_arcs, chosen_base)
    plot_active_arcs_3d_grid(Nodes, active_arcs)

if __name__ == "__main__":
    main()