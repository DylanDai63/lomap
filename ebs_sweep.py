# -*- coding: utf-8 -*-
# Automated Heterogeneous ECBS Sweep
# Varies: w = {1, 1.5, 2}, num_agents = {2,4,6,8,10,12,14,16}
# Map: 15x15 (fixed)
# Saves: res.txt, robot_paths_heter_ecbs.yaml, robot_paths_heter_ecbs_solution.yaml
# Directory: ~/Desktop/ECBS_{w}_{map_size}_map/{num_agents}/

from __future__ import print_function
import os
import sys
import yaml
import time
import numpy as np
from lomap import Fsa, Ts, ts_times_fsa
import networkx as nx
import heapq
import copy
from collections import defaultdict


# ===========================
# FULL AGENT POOL (8 slow + 8 fast = 16 max)
# ===========================
ALL_SLOW_AGENTS = [
    {'start': [19, 19], 'end': [0, 0], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
    {'start': [18, 19], 'end': [1, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
    {'start': [17, 19], 'end': [2, 0], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'slow'},
    {'start': [16, 19], 'end': [3, 0], 'formula': '(F (green & F (blue & F red)))', 'agent_type': 'slow'},
    {'start': [15, 19], 'end': [4, 0], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
    {'start': [14, 19], 'end': [5, 0], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
    {'start': [13, 19], 'end': [6, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
    {'start': [12, 19], 'end': [7, 0], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'slow'},
    {'start': [11, 19], 'end': [8, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
    {'start': [10, 19], 'end': [9, 0], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
]

ALL_FAST_AGENTS = [
    {'start': [0, 0], 'end': [19, 19], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'fast'},
    {'start': [1, 0], 'end': [18, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
    {'start': [2, 0], 'end': [17, 19], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
    {'start': [3, 0], 'end': [16, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
    {'start': [4, 0], 'end': [15, 19], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'fast'},
    {'start': [5, 0], 'end': [14, 19], 'formula': '(F (blue & F (green & F red)))', 'agent_type': 'fast'},
    {'start': [6, 0], 'end': [13, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
    {'start': [7, 0], 'end': [12, 19], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
    {'start': [8, 0], 'end': [11, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
    {'start': [9, 0], 'end': [10, 19], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'fast'},
]

def setup_agents_for_count(num_agents):
    """Select agents for a given total count (half slow, half fast)."""
    assert num_agents % 2 == 0 and 2 <= num_agents <= 16, \
        "num_agents must be even, 2-16, got {}".format(num_agents)
    half = num_agents // 2
    agent_configs = ALL_SLOW_AGENTS[:half] + ALL_FAST_AGENTS[:half]
    start_positions = [c['start'] for c in agent_configs]
    end_positions = [c['end'] for c in agent_configs]
    formulas = [c['formula'] for c in agent_configs]
    agent_types = [c['agent_type'] for c in agent_configs]
    return num_agents, start_positions, end_positions, formulas, agent_types


# ===========================
# ECBS Data Structures
# ===========================
_ct_node_counter = 0


class ECBSCTNode(object):
    def __init__(self, constraints, solution, solution_cost, lower_bounds):
        global _ct_node_counter
        self.uid = _ct_node_counter
        _ct_node_counter += 1
        self.constraints = constraints
        self.solution = solution
        self.solution_cost = solution_cost
        self.lower_bounds = lower_bounds
        self.cost = sum(self.solution_cost.values())
        self.lb = sum(self.lower_bounds.values())
        self.num_conflicts = 0

    def __lt__(self, other):
        return self.lb < other.lb


class FocalSearchNode(object):
    def __init__(self, pa_node, g_cost, conflict_count, parent=None):
        self.pa_node = pa_node
        self.g_cost = g_cost
        self.conflict_count = conflict_count
        self.parent = parent

    def __lt__(self, other):
        return self.g_cost < other.g_cost


# ===========================
# Helper Functions
# ===========================
def _get_full_coords(ts_node_name):
    parts = ts_node_name.split('_')
    return int(parts[1]), int(parts[2]), int(parts[3][1:])


def build_occupation_maps_heter(other_paths):
    vertex_set = set()
    for agent_id, path in other_paths.items():
        for pa_node in path:
            vertex_set.add(pa_node[0])
    return vertex_set


def count_conflicts_at_node_heter(pa_node, vertex_set):
    return 1 if pa_node[0] in vertex_set else 0


def count_all_conflicts_heter(solution, agent_types):
    if not solution:
        return 0
    total = 0
    node_agents = defaultdict(set)
    for agent_id, path in solution.items():
        for pa_node in path:
            node_agents[pa_node[0]].add(agent_id)
    for ts_node, agents in node_agents.items():
        n = len(agents)
        if n > 1:
            total += n * (n - 1) // 2
    edge_index = {}
    for agent_id in sorted(solution.keys()):
        path = solution[agent_id]
        for step in range(len(path) - 1):
            fx, fy, ft = _get_full_coords(path[step][0])
            tx, ty, tt = _get_full_coords(path[step + 1][0])
            if fx == tx and fy == ty:
                continue
            spatial = ((fx, fy), (tx, ty))
            reverse = ((tx, ty), (fx, fy))
            if reverse in edge_index:
                for (oid, ost, oft, ott) in edge_index[reverse]:
                    ti = agent_types[oid]
                    tj = agent_types[agent_id]
                    if ti == tj:
                        if not (tt <= oft or ott <= ft):
                            total += 1
                    else:
                        if ft == oft or tt == ott:
                            total += 1
            if spatial not in edge_index:
                edge_index[spatial] = []
            edge_index[spatial].append((agent_id, step, ft, tt))
    return total


def find_first_conflict_heter(solution, agent_types):
    if not solution:
        return None
    node_occupancy = {}
    for agent_id in sorted(solution.keys()):
        path = solution[agent_id]
        for step, pa_node in enumerate(path):
            ts_node = pa_node[0]
            if ts_node in node_occupancy:
                other_agent, other_step = node_occupancy[ts_node]
                x, y, t = _get_full_coords(ts_node)
                return {
                    'type': 'node', 'agent1': other_agent, 'agent2': agent_id,
                    'step1': other_step, 'step2': step, 'time': t
                }
            node_occupancy[ts_node] = (agent_id, step)
    edge_index = {}
    for agent_id in sorted(solution.keys()):
        path = solution[agent_id]
        for step in range(len(path) - 1):
            fx, fy, ft = _get_full_coords(path[step][0])
            tx, ty, tt = _get_full_coords(path[step + 1][0])
            if fx == tx and fy == ty:
                continue
            spatial = ((fx, fy), (tx, ty))
            reverse = ((tx, ty), (fx, fy))
            if reverse in edge_index:
                for (oid, ost, oft, ott) in edge_index[reverse]:
                    ti = agent_types[oid]
                    tj = agent_types[agent_id]
                    is_conflict = False
                    if ti == tj:
                        if not (tt <= oft or ott <= ft):
                            is_conflict = True
                    else:
                        if ft == oft or tt == ott:
                            is_conflict = True
                    if is_conflict:
                        return {
                            'type': 'edge', 'agent1': oid, 'agent2': agent_id,
                            'step1': ost, 'step2': step, 'time': ft
                        }
            if spatial not in edge_index:
                edge_index[spatial] = []
            edge_index[spatial].append((agent_id, step, ft, tt))
    return None


def find_agent_final_states_pa(pa_graph, target_pos, agent_id):
    final_nodes = set()
    for node in pa_graph.nodes():
        fsa_state = node[1]
        if fsa_state == u'accept_all' or fsa_state[0:6] == u'accept':
            x, y, t = _get_full_coords(node[0])
            if [x, y] == target_pos and t == 100:
                final_nodes.add(node)
    print("Agent {}: {} final states at position {}".format(
        agent_id, len(final_nodes), target_pos))
    return final_nodes


def find_single_agent_path_focal(graph, start_node, final_nodes, constraints,
                                  other_paths, w, weight='confidence_weight'):
    g_copy = graph.copy()
    for (agent_id, c_type, c_value, c_time) in constraints:
        if c_type == 'node':
            if g_copy.has_node(c_value):
                g_copy.remove_node(c_value)
        elif c_type == 'edge':
            u, v = c_value
            if g_copy.has_edge(u, v):
                g_copy.remove_edge(u, v)
    if not g_copy.has_node(start_node):
        return None, 0, float('inf')
    vertex_set = build_occupation_maps_heter(other_paths)
    initial_conflicts = count_conflicts_at_node_heter(start_node, vertex_set)
    start_search_node = FocalSearchNode(
        pa_node=start_node, g_cost=0,
        conflict_count=initial_conflicts, parent=None)
    node_counter = 0
    open_list = []
    heapq.heappush(open_list, (0, node_counter, start_search_node))
    node_counter += 1
    best_g = {start_node: 0}
    closed = set()
    g_min = -1.0
    focal_list = []
    while open_list:
        while open_list and open_list[0][2].pa_node in closed:
            heapq.heappop(open_list)
        if not open_list:
            break
        new_g_min = open_list[0][0]
        if new_g_min != g_min:
            g_min = new_g_min
            focal_list = []
            focal_threshold = w * g_min
            for entry in open_list:
                g_val, uid, snode = entry
                if snode.pa_node not in closed and g_val <= focal_threshold:
                    heapq.heappush(focal_list,
                                   (snode.conflict_count, snode.g_cost, uid, snode))
        current = None
        while focal_list:
            _, _, _, candidate = heapq.heappop(focal_list)
            if candidate.pa_node not in closed:
                current = candidate
                break
        if current is None:
            while open_list and open_list[0][2].pa_node in closed:
                heapq.heappop(open_list)
            if not open_list:
                break
            _, _, current = heapq.heappop(open_list)
        closed.add(current.pa_node)
        if current.pa_node in final_nodes:
            path = []
            node = current
            while node is not None:
                path.append(node.pa_node)
                node = node.parent
            path.reverse()
            return path, current.g_cost, g_min
        for neighbor in g_copy.successors(current.pa_node):
            if neighbor in closed:
                continue
            edge_cost = g_copy[current.pa_node][neighbor][0][weight]
            new_g = current.g_cost + edge_cost
            if neighbor not in best_g or new_g < best_g[neighbor]:
                best_g[neighbor] = new_g
                new_conflicts = current.conflict_count + count_conflicts_at_node_heter(
                    neighbor, vertex_set)
                new_node = FocalSearchNode(
                    pa_node=neighbor, g_cost=new_g,
                    conflict_count=new_conflicts, parent=current)
                heapq.heappush(open_list, (new_g, node_counter, new_node))
                if new_g <= w * g_min:
                    heapq.heappush(focal_list,
                                   (new_conflicts, new_g, node_counter, new_node))
                node_counter += 1
    return None, 0, float('inf')


# ===========================
# Main ECBS Algorithm
# ===========================
base_slow_ts = None
base_fast_ts = None


def ecbs(initial_pa_states, end_positions, formulas, agent_types, ap, w=1.1):
    global _ct_node_counter
    _ct_node_counter = 0  # Reset counter for each run

    print("--- Heterogeneous ECBS(w={}) Initializing ---".format(w))
    num_agents = len(initial_pa_states)
    agent_graphs = {}
    agent_final_states = {}
    for i in range(num_agents):
        fsa = Fsa(props=ap, multi=False)
        fsa.from_formula(formulas[i])
        if agent_types[i] == 'slow':
            pa = ts_times_fsa(base_slow_ts, fsa)
        else:
            pa = ts_times_fsa(base_fast_ts, fsa)
        agent_graphs[i] = pa.g
        finals = find_agent_final_states_pa(pa.g, end_positions[i], i)
        if not finals:
            print("ERROR: Agent {} ({}) has no final states at {}!".format(
                i, agent_types[i], end_positions[i]))
            return None
        agent_final_states[i] = finals
    initial_solution = {}
    initial_cost = {}
    initial_lb = {}
    for i in range(num_agents):
        path, cost, lb = find_single_agent_path_focal(
            agent_graphs[i], initial_pa_states[i], agent_final_states[i],
            [], {}, w, weight='confidence_weight')
        if path is None:
            print("No solution: Agent {} ({}) cannot find initial path.".format(
                i, agent_types[i]))
            return None
        initial_solution[i] = path
        initial_cost[i] = cost
        initial_lb[i] = lb
        print("Agent {} ({}) initial path: cost={:.2f}, lb={:.2f}".format(
            i, agent_types[i], cost, lb))
    root = ECBSCTNode({}, initial_solution, initial_cost, initial_lb)
    root.num_conflicts = count_all_conflicts_heter(initial_solution, agent_types)
    print("Root: cost={:.2f}, lb={:.2f}, conflicts={}".format(
        root.cost, root.lb, root.num_conflicts))
    open_h = [root]
    heapq.heapify(open_h)
    expanded_set = set()
    ct_counter = 0
    while open_h:
        while open_h and open_h[0].uid in expanded_set:
            heapq.heappop(open_h)
        if not open_h:
            break
        LB = open_h[0].lb
        focal_threshold = w * LB
        focal_candidates = []
        for node in open_h:
            if node.uid not in expanded_set and node.cost <= focal_threshold:
                focal_candidates.append(node)
        if not focal_candidates:
            break
        focal_candidates.sort(key=lambda n: (n.num_conflicts, n.cost))
        p = focal_candidates[0]
        expanded_set.add(p.uid)
        ct_counter += 1
        total_constraints = sum(len(v) for v in p.constraints.values())
        print("\nECBS CT node #{}: cost={:.2f}, lb={:.2f}, conflicts={}, constraints={}".format(
            ct_counter, p.cost, p.lb, p.num_conflicts, total_constraints))
        conflict = find_first_conflict_heter(p.solution, agent_types)
        if conflict is None:
            print("*** Heterogeneous ECBS Solution Found! Cost={:.2f}, Bound w*LB={:.2f} ***".format(
                p.cost, w * LB))
            return p.solution
        if conflict['type'] == 'node':
            print("  NODE conflict: Agents {} ({}) and {} ({}) at time {}".format(
                conflict['agent1'], agent_types[conflict['agent1']],
                conflict['agent2'], agent_types[conflict['agent2']],
                conflict['time']))
        elif conflict['type'] == 'edge':
            print("  SWAP conflict: Agents {} ({}) and {} ({}) at time {}".format(
                conflict['agent1'], agent_types[conflict['agent1']],
                conflict['agent2'], agent_types[conflict['agent2']],
                conflict['time']))
        for branch in range(2):
            if branch == 0:
                agent_id = conflict['agent1']
                step = conflict['step1']
            else:
                agent_id = conflict['agent2']
                step = conflict['step2']
            new_constraints = copy.deepcopy(p.constraints)
            if agent_id not in new_constraints:
                new_constraints[agent_id] = []
            if conflict['type'] == 'node':
                pa_node = p.solution[agent_id][step]
                constraint = (agent_id, 'node', pa_node, conflict['time'])
            else:
                pa_edge = (p.solution[agent_id][step],
                           p.solution[agent_id][step + 1])
                constraint = (agent_id, 'edge', pa_edge, conflict['time'])
            new_constraints[agent_id].append(constraint)
            other_paths = {aid: path for aid, path in p.solution.items()
                           if aid != agent_id}
            new_path, new_cost, new_lb = find_single_agent_path_focal(
                agent_graphs[agent_id], initial_pa_states[agent_id],
                agent_final_states[agent_id],
                new_constraints.get(agent_id, []),
                other_paths, w, weight='confidence_weight')
            if new_path is not None:
                new_solution = copy.deepcopy(p.solution)
                new_solution_cost = copy.deepcopy(p.solution_cost)
                new_lower_bounds = copy.deepcopy(p.lower_bounds)
                new_solution[agent_id] = new_path
                new_solution_cost[agent_id] = new_cost
                new_lower_bounds[agent_id] = new_lb
                child = ECBSCTNode(new_constraints, new_solution,
                                   new_solution_cost, new_lower_bounds)
                child.num_conflicts = count_all_conflicts_heter(
                    new_solution, agent_types)
                heapq.heappush(open_h, child)
            else:
                print("  Branch pruned: Agent {} ({}) has no path.".format(
                    agent_id, agent_types[agent_id]))
    return None


def parse_paths_to_coords(raw_paths, agent_types):
    coordinate_paths = []
    for i, path in enumerate(raw_paths):
        coord_path = []
        for node_tuple in path:
            node_id = node_tuple[0]
            x, y, t = _get_full_coords(node_id)
            coord_path.append((x, y, t))
        if coord_path:
            coordinate_paths.append(coord_path)
    return coordinate_paths


# ===========================
# AUTOMATED SWEEP
# ===========================
if __name__ == '__main__':
    print("=" * 60)
    print("Automated Heterogeneous ECBS Sweep")
    print("=" * 60)

    np.random.seed(42)

    # ---- Sweep parameters ----
    w_values = [1.5, 1]
    agent_counts = [2, 4, 6, 8, 10]
    map_size = 20

    # ---- File paths for transition systems ----
    slow_graph_yaml_file = '/home/dylan/PycharmProjects/node_generation_simple_obsticle/sipp_graph_slow.yaml'
    fast_graph_yaml_file = '/home/dylan/PycharmProjects/node_generation_simple_obsticle/sipp_graph_fast.yaml'

    # ---- Base output directory ----
    base_output_dir = os.path.expanduser('~/Desktop')

    # ---- Load transition systems (once) ----
    print("\nLoading transition systems...")
    try:
        original_slow_ts = Ts.load(slow_graph_yaml_file)
        base_slow_ts = original_slow_ts
        print("Loaded slow TS: {} nodes, {} edges".format(
            original_slow_ts.g.number_of_nodes(), original_slow_ts.g.number_of_edges()))
    except IOError:
        print("Error: '{}' not found.".format(slow_graph_yaml_file))
        sys.exit(1)

    try:
        original_fast_ts = Ts.load(fast_graph_yaml_file)
        base_fast_ts = original_fast_ts
        print("Loaded fast TS: {} nodes, {} edges".format(
            original_fast_ts.g.number_of_nodes(), original_fast_ts.g.number_of_edges()))
    except IOError:
        print("Error: '{}' not found.".format(fast_graph_yaml_file))
        sys.exit(1)

    ap = {'grey', 'blue', 'yellow', 'red', 'green'}

    # ---- Run sweep ----
    total_runs = len(w_values) * len(agent_counts)
    run_idx = 0

    for w in w_values:
        # Directory name: w=1 -> "ECBS_1_15_map", w=1.5 -> "ECBS_1_5_15_map", w=2 -> "ECBS_2_15_map"
        w_str = str(w).replace('.', '_')
        ecbs_dir_name = 'ECBS_{}_{}_{}'.format(w_str, map_size, 'map')

        for num_agents in agent_counts:
            run_idx += 1
            print("\n" + "=" * 60)
            print("RUN {}/{}: w={}, agents={} ({} slow + {} fast), map={}x{}".format(
                run_idx, total_runs, w, num_agents,
                num_agents // 2, num_agents // 2, map_size, map_size))
            print("=" * 60)

            # Create output directory
            output_dir = os.path.join(base_output_dir, ecbs_dir_name, str(num_agents))
            if not os.path.exists(output_dir):
                os.makedirs(output_dir)

            output_paths_file = os.path.join(output_dir, 'robot_paths_heter_ecbs.yaml')
            output_solution_file = os.path.join(output_dir, 'robot_paths_heter_ecbs_solution.yaml')
            output_res_file = os.path.join(output_dir, 'res.txt')

            # Setup agents for this count
            n, start_positions, end_positions, formulas, agent_types = \
                setup_agents_for_count(num_agents)

            # Setup TS init states for ALL start positions used in this run
            # We need to re-initialize .init sets for each run
            original_slow_ts.init = set()
            original_fast_ts.init = set()

            for u in original_slow_ts.g.nodes():
                original_slow_ts.g.node[u]['prop'] = {original_slow_ts.g.node[u]['color']}
                node_part = u.split('_')
                node_time = int(node_part[3][1:])
                pos_x = int(node_part[1])
                pos_y = int(node_part[2])
                if node_time == 0 and [pos_x, pos_y] in start_positions:
                    original_slow_ts.init.add(u)

            for u in original_fast_ts.g.nodes():
                original_fast_ts.g.node[u]['prop'] = {original_fast_ts.g.node[u]['color']}
                node_part = u.split('_')
                node_time = int(node_part[3][1:])
                pos_x = int(node_part[1])
                pos_y = int(node_part[2])
                if node_time == 0 and [pos_x, pos_y] in start_positions:
                    original_fast_ts.init.add(u)

            # Build initial PA states
            fsa_init = u'T0_init'
            initial_pa_states = []
            for pos in start_positions:
                ts_init = 'n_{}_{}_t0'.format(pos[0], pos[1])
                initial_pa_states.append((ts_init, fsa_init))

            # Run ECBS with timing
            start_time = time.time()
            solution = ecbs(initial_pa_states, end_positions, formulas,
                            agent_types, ap, w)
            elapsed = time.time() - start_time

            # Save timing
            with open(output_res_file, 'w') as f:
                f.write("{:.6f}\n".format(elapsed))
            print("Elapsed time: {:.6f} seconds. -> {}".format(elapsed, output_res_file))

            if solution is None:
                print("FAILED: No solution found for w={}, agents={}".format(
                    w, num_agents))
                # Save empty result to indicate failure
                with open(output_paths_file, 'w') as f:
                    yaml.dump({'status': 'no_solution', 'agent_types': agent_types,
                               'robot_paths': []}, f, default_flow_style=False)
                with open(output_solution_file, 'w') as f:
                    yaml.dump({'status': 'no_solution', 'robot_paths': []},
                              f, default_flow_style=False)
            else:
                print("SUCCESS: Solution found!")
                for agent_id in sorted(solution.keys()):
                    path = solution[agent_id]
                    print("  Agent {} ({}): path length = {}".format(
                        agent_id, agent_types[agent_id], len(path)))

                # Save raw solution
                solution_list = [solution[i] for i in sorted(solution.keys())]
                with open(output_solution_file, 'w') as f:
                    yaml.dump({'robot_paths': solution_list}, f,
                              default_flow_style=False)

                # Save coordinate paths
                coordinate_paths = parse_paths_to_coords(solution_list, agent_types)
                output_data = {
                    'agent_types': agent_types,
                    'robot_paths': coordinate_paths
                }
                with open(output_paths_file, 'w') as f:
                    yaml.dump(output_data, f, default_flow_style=False)

                print("Saved -> {}".format(output_dir))

    # ---- Summary ----
    print("\n" + "=" * 60)
    print("SWEEP COMPLETE: {} runs finished".format(total_runs))
    print("Results in: ~/Desktop/ECBS_*_{}_map/*/".format(map_size))
    print("=" * 60)