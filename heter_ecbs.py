# -*- coding: utf-8 -*-
# Heterogeneous ECBS for Multi-Agent LTL Planning
# Handles both fast (move_duration=1) and slow (move_duration=2) agent types
# ECBS(w) guarantees solution cost <= w * C*
from __future__ import print_function

import yaml
from lomap import Fsa
from lomap import Ts
from lomap import ts_times_fsa
import networkx as nx
import heapq
import copy
from collections import defaultdict
from utility import tic, toc


# ===========================
# AGENT CONFIGURATION SECTION
# ===========================
def setup_agents():
    """Configure all agents with heterogeneous types - matches PBS setup"""
    agent_configs = [
        # slow
        {
            'start': [14, 14],
            'end': [0, 0],
            'formula': '(F (blue & F (red & F yellow)))',
            'agent_type': 'slow'
        },
        {
            'start': [13, 14],
            'end': [1, 0],
            'formula': '(F (green & F (red & F yellow)))',
            'agent_type': 'slow'
        },
        {
            'start': [12, 14],
            'end': [2, 0],
            'formula': '(F (blue & F (yellow & F green)))',
            'agent_type': 'slow'
        },
        {
            'start': [11, 14],
            'end': [3, 0],
            'formula': '(F (green & F (blue & F red)))',
            'agent_type': 'slow'
        },
        {
            'start': [10, 14],
            'end': [4, 0],
            'formula': '(F (blue & F (red & F green)))',
            'agent_type': 'slow'
        },
        # 5 - 9
        {
            'start': [9, 14],
            'end': [5, 0],
            'formula': '(F (blue & F (red & F yellow)))',
            # 'formula': '(F (blue))',
            'agent_type': 'slow'
        },
        {
            'start': [8, 14],
            'end': [6, 0],
            'formula': '(F (green & F (red & F yellow)))',
            'agent_type': 'slow'
        },
        {
            'start': [7, 14],
            'end': [7, 0],
            'formula': '(F (blue & F (yellow & F green)))',
            'agent_type': 'slow'
        },
        # {
        #     'start': [6, 14],
        #     'end': [8, 0],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [5, 14],
        #     'end': [9, 0],
        #     'formula': '(F (blue & F (red & F green)))',
        #     'agent_type': 'slow'
        # },
        # # 10 - 14
        # {
        #     'start': [4, 14],
        #     'end': [10, 0],
        #     'formula': '(F (blue & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [3, 14],
        #     'end': [11, 0],
        #     'formula': '(F (green & F (red & F blue)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [2, 14],
        #     'end': [12, 0],
        #     'formula': '(F (blue & F (yellow & F green)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [1, 14],
        #     'end': [13, 0],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [0, 14],
        #     'end': [14, 0],
        #     'formula': '(F (blue & F (red & F green)))',
        #     'agent_type': 'slow'
        # },
        # # 15 - 19
        # {
        #     'start': [14, 13],
        #     'end': [0, 1],
        #     'formula': '(F (blue & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [13, 13],
        #     'end': [1, 1],
        #     'formula': '(F (green & F (red & F blue)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [12, 13],
        #     'end': [2, 1],
        #     'formula': '(F (blue))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [11, 13],
        #     'end': [3, 1],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [10, 13],
        #     'end': [4, 1],
        #     'formula': '(F (blue))',
        #     'agent_type': 'slow'
        # },
        # # 20 - 24
        # {
        #     'start': [9, 13],
        #     'end': [5, 1],
        #     'formula': '(F (blue & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [8, 13],
        #     'end': [6, 1],
        #     'formula': '(F (green & F (red & F blue)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [7, 13],
        #     'end': [7, 1],
        #     'formula': '(F (blue))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [6, 13],
        #     'end': [8, 1],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'slow'
        # },
        # {
        #     'start': [5, 13],
        #     'end': [9, 1],
        #     'formula': '(F (blue & F (red & F green)))',
        #     'agent_type': 'slow'
        # },
        # 0-4
        {
            'start': [0, 0],
            'end': [14, 14],
            'formula': '(F (blue & F (red & F yellow)))',
            'agent_type': 'fast'
        },
        {
            'start': [1, 0],
            'end': [13, 14],
            'formula': '(F (green & F (red & F yellow)))',
            'agent_type': 'fast'
        },
        {
            'start': [2, 0],
            'end': [12, 14],
            'formula': '(F (blue & F (yellow & F green)))',
            'agent_type': 'fast'
        },
        {
            'start': [3, 0],
            'end': [11, 14],
            'formula': '(F (green & F (red & F yellow)))',
            # 'formula': '(F green)',
            'agent_type': 'fast'
        },
        {
            'start': [4, 0],
            'end': [10, 14],
            'formula': '(F (blue & F (red & F green)))',
            'agent_type': 'fast'
        },
        # 5 - 9
        {
            'start': [5, 0],
            'end': [9, 14],
            'formula': '(F (blue & F (green & F red)))',
            'agent_type': 'fast'
        },
        {
            'start': [6, 0],
            'end': [8, 14],
            'formula': '(F (green & F (red & F yellow)))',
            'agent_type': 'fast'
        },
        {
            'start': [7, 0],
            'end': [7, 14],
            'formula': '(F (blue & F (yellow & F green)))',
            'agent_type': 'fast'
        },
        # {
        #     'start': [8, 0],
        #     'end': [6, 14],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     # 'formula': '(F green)',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [9, 0],
        #     'end': [5, 14],
        #     'formula': '(F (blue & F (red & F yellow)))',
        #     'agent_type': 'fast'
        # },
        # # 10 - 14
        # {
        #     'start': [10, 0],
        #     'end': [4, 14],
        #     'formula': '(F (green & F (blue & F red)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [11, 0],
        #     'end': [3, 14],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [12, 0],
        #     'end': [2, 14],
        #     'formula': '(F (blue & F (yellow & F green)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [13, 0],
        #     'end': [1, 14],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     # 'formula': '(F green)',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [14, 0],
        #     'end': [0, 14],
        #     'formula': '(F (green & F (red & F blue)))',
        #     'agent_type': 'fast'
        # },
        # # 15 - 19
        # {
        #     'start': [0, 1],
        #     'end': [14, 13],
        #     'formula': '(F (green & F (blue & F red)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [1, 1],
        #     'end': [13, 13],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [2, 1],
        #     'end': [12, 13],
        #     'formula': '(F (blue & F (yellow & F green)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [3, 1],
        #     'end': [11, 13],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     # 'formula': '(F green)',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [4, 1],
        #     'end': [10, 13],
        #     'formula': '(F (green & F (red & F blue)))',
        #     'agent_type': 'fast'
        # },
        # # 20 - 24
        # {
        #     'start': [5, 1],
        #     'end': [9, 13],
        #     'formula': '(F (green & F (blue & F red)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [6, 1],
        #     'end': [8, 13],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [7, 1],
        #     'end': [7, 13],
        #     'formula': '(F (blue & F (yellow & F green)))',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [8, 1],
        #     'end': [6, 13],
        #     'formula': '(F (green & F (red & F yellow)))',
        #     # 'formula': '(F green)',
        #     'agent_type': 'fast'
        # },
        # {
        #     'start': [9, 1],
        #     'end': [5, 13],
        #     'formula': '(F (green & F (red & F blue)))',
        #     'agent_type': 'fast'
        # },
    ]

    # agent_configs = [
        # slow 0-4
        # {'start': [19, 19], 'end': [0, 0], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [18, 19], 'end': [1, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [17, 19], 'end': [2, 0], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'slow'},
        # {'start': [16, 19], 'end': [3, 0], 'formula': '(F (green & F (blue & F red)))', 'agent_type': 'slow'},
        # {'start': [15, 19], 'end': [4, 0], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
        # slow 5-9
        # {'start': [14, 19], 'end': [5, 0], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [13, 19], 'end': [6, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [12, 19], 'end': [7, 0], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'slow'},
        # {'start': [11, 19], 'end': [8, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [10, 19], 'end': [9, 0], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
        # # slow 10-14
        # {'start': [9, 19], 'end': [10, 0], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [8, 19], 'end': [11, 0], 'formula': '(F (green & F (red & F blue)))', 'agent_type': 'slow'},
        # {'start': [7, 19], 'end': [12, 0], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'slow'},
        # {'start': [6, 19], 'end': [13, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [5, 19], 'end': [14, 0], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
        # # slow 15-19
        # {'start': [4, 19], 'end': [15, 0], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [3, 19], 'end': [16, 0], 'formula': '(F (green & F (red & F blue)))', 'agent_type': 'slow'},
        # {'start': [2, 19], 'end': [17, 0], 'formula': '(F (blue))', 'agent_type': 'slow'},
        # {'start': [1, 19], 'end': [18, 0], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [0, 19], 'end': [19, 0], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
        # # slow 20-24
        # {'start': [19, 18], 'end': [0, 1], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [18, 18], 'end': [1, 1], 'formula': '(F (green & F (red & F blue)))', 'agent_type': 'slow'},
        # {'start': [17, 18], 'end': [2, 1], 'formula': '(F (blue))', 'agent_type': 'slow'},
        # {'start': [16, 18], 'end': [3, 1], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'slow'},
        # {'start': [15, 18], 'end': [4, 1], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'slow'},
        # fast 0-4
        # {'start': [0, 0], 'end': [19, 19], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [1, 0], 'end': [18, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [2, 0], 'end': [17, 19], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
        # {'start': [3, 0], 'end': [16, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [4, 0], 'end': [15, 19], 'formula': '(F (blue & F (red & F green)))', 'agent_type': 'fast'},
        # fast 5-9
        # {'start': [5, 0], 'end': [14, 19], 'formula': '(F (blue & F (green & F red)))', 'agent_type': 'fast'},
        # {'start': [6, 0], 'end': [13, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [7, 0], 'end': [12, 19], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
        # {'start': [8, 0], 'end': [11, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [9, 0], 'end': [10, 19], 'formula': '(F (blue & F (red & F yellow)))', 'agent_type': 'fast'},
        # # fast 10-14
        # {'start': [10, 0], 'end': [9, 19], 'formula': '(F (green & F (blue & F red)))', 'agent_type': 'fast'},
        # {'start': [11, 0], 'end': [8, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [12, 0], 'end': [7, 19], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
        # {'start': [13, 0], 'end': [6, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [14, 0], 'end': [5, 19], 'formula': '(F (green & F (red & F blue)))', 'agent_type': 'fast'},
        # # fast 15-19
        # {'start': [15, 0], 'end': [4, 19], 'formula': '(F (green & F (blue & F red)))', 'agent_type': 'fast'},
        # {'start': [16, 0], 'end': [3, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [17, 0], 'end': [2, 19], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
        # {'start': [18, 0], 'end': [1, 19], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [19, 0], 'end': [0, 19], 'formula': '(F (green & F (red & F blue)))', 'agent_type': 'fast'},
        # # fast 20-24
        # {'start': [0, 1], 'end': [19, 18], 'formula': '(F (green & F (blue & F red)))', 'agent_type': 'fast'},
        # {'start': [1, 1], 'end': [18, 18], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [2, 1], 'end': [17, 18], 'formula': '(F (blue & F (yellow & F green)))', 'agent_type': 'fast'},
        # {'start': [3, 1], 'end': [16, 18], 'formula': '(F (green & F (red & F yellow)))', 'agent_type': 'fast'},
        # {'start': [4, 1], 'end': [15, 18], 'formula': '(F (green & F (red & F blue)))', 'agent_type': 'fast'},
    # ]

    num_agents = len(agent_configs)
    start_positions = [c['start'] for c in agent_configs]
    end_positions = [c['end'] for c in agent_configs]
    formulas = [c['formula'] for c in agent_configs]
    agent_types = [c['agent_type'] for c in agent_configs]
    return num_agents, start_positions, end_positions, formulas, agent_types


# --- ECBS Data Structures ---

_ct_node_counter = 0

class ECBSCTNode(object):
    """Constraint Tree node for ECBS."""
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
    """A node in the low-level focal Dijkstra search."""
    def __init__(self, pa_node, g_cost, conflict_count, parent=None):
        self.pa_node = pa_node
        self.g_cost = g_cost
        self.conflict_count = conflict_count
        self.parent = parent

    def __lt__(self, other):
        return self.g_cost < other.g_cost


# --- Helper Functions ---

def _get_coords_from_node(ts_node_name):
    """Parses 'n_x_y_t...' and returns (x, y)."""
    parts = ts_node_name.split('_')
    return (int(parts[1]), int(parts[2]))


def _get_timestep_from_node(pa_node):
    """Extract timestep from PA node TS component. e.g. 'n_4_5_t7' -> 7"""
    return int(pa_node[0].split('_')[3][1:])


def _get_full_coords(ts_node_name):
    """Parses 'n_x_y_tT' and returns (x, y, t)."""
    parts = ts_node_name.split('_')
    return int(parts[1]), int(parts[2]), int(parts[3][1:])


# --- Occupation Maps for Focal Search ---

def build_occupation_maps_heter(other_paths):
    """
    Build occupation maps from all other agents' paths.
    Uses TS node names as keys (encode x,y,t directly) for heterogeneous support.
    Returns vertex_set: set of TS node names occupied.
    """
    vertex_set = set()
    for agent_id, path in other_paths.items():
        for pa_node in path:
            vertex_set.add(pa_node[0])
    return vertex_set


def count_conflicts_at_node_heter(pa_node, vertex_set):
    """
    Count vertex conflicts for focal search heuristic.
    Swap conflicts are omitted for efficiency - they are caught by high-level detection.
    """
    return 1 if pa_node[0] in vertex_set else 0


# --- Heterogeneous Conflict Counting (h1 heuristic) ---

def count_all_conflicts_heter(solution, agent_types):
    """Count total heterogeneous conflicts (vertex + swap) for FOCAL_H ordering."""
    if not solution:
        return 0

    total = 0

    # Vertex conflicts: group by TS node, count pairs
    node_agents = defaultdict(set)
    for agent_id, path in solution.items():
        for pa_node in path:
            node_agents[pa_node[0]].add(agent_id)
    for ts_node, agents in node_agents.items():
        n = len(agents)
        if n > 1:
            total += n * (n - 1) // 2

    # Swap conflicts: index edges by spatial endpoints, check reverses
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


# --- Heterogeneous Conflict Detection ---

def find_first_conflict_heter(solution, agent_types):
    """
    Find first heterogeneous conflict. Returns conflict dict with step indices
    for both agents so constraints can target the correct PA nodes/edges.
    """
    if not solution:
        return None

    # Phase 1: Node conflicts
    node_occupancy = {}
    for agent_id in sorted(solution.keys()):
        path = solution[agent_id]
        for step, pa_node in enumerate(path):
            ts_node = pa_node[0]
            if ts_node in node_occupancy:
                other_agent, other_step = node_occupancy[ts_node]
                x, y, t = _get_full_coords(ts_node)
                return {
                    'type': 'node',
                    'agent1': other_agent,
                    'agent2': agent_id,
                    'step1': other_step,
                    'step2': step,
                    'time': t
                }
            node_occupancy[ts_node] = (agent_id, step)

    # Phase 2: Swap/edge conflicts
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
                            'type': 'edge',
                            'agent1': oid,
                            'agent2': agent_id,
                            'step1': ost,
                            'step2': step,
                            'time': ft
                        }

            if spatial not in edge_index:
                edge_index[spatial] = []
            edge_index[spatial].append((agent_id, step, ft, tt))

    return None


# --- Find Final States ---

def find_agent_final_states_pa(pa_graph, target_pos, agent_id):
    """Find accepting PA states at target position with t=100."""
    final_nodes = set()
    for node in pa_graph.nodes():
        fsa_state = node[1]
        if fsa_state == u'accept_all' or fsa_state[0:6] == u'accept':
            x, y, t = _get_full_coords(node[0])
            if [x, y] == target_pos and t == 80:
                final_nodes.add(node)
    print("Agent {}: {} final states at position {}".format(
        agent_id, len(final_nodes), target_pos))
    return final_nodes


# --- Low-Level Focal Search ---

def find_single_agent_path_focal(graph, start_node, final_nodes, constraints,
                                  other_paths, w, weight='confidence_weight'):
    """
    Focal Dijkstra on PA graph with heterogeneous occupation maps.
    OPEN by g-cost, FOCAL = {n : g <= w * g_min} by conflict_count.
    Returns (path, cost, lower_bound) or (None, 0, inf).
    """
    # Apply constraints via graph surgery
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

    # Precompute occupation maps (heterogeneous: TS node name based)
    vertex_set = build_occupation_maps_heter(other_paths)

    # Initialize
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
        # Clean stale from OPEN top
        while open_list and open_list[0][2].pa_node in closed:
            heapq.heappop(open_list)
        if not open_list:
            break

        new_g_min = open_list[0][0]

        # Rebuild FOCAL when g_min changes
        if new_g_min != g_min:
            g_min = new_g_min
            focal_list = []
            focal_threshold = w * g_min
            for entry in open_list:
                g_val, uid, snode = entry
                if snode.pa_node not in closed and g_val <= focal_threshold:
                    heapq.heappush(focal_list,
                                   (snode.conflict_count, snode.g_cost, uid, snode))

        # Pop from FOCAL
        current = None
        while focal_list:
            _, _, _, candidate = heapq.heappop(focal_list)
            if candidate.pa_node not in closed:
                current = candidate
                break

        # Fallback to OPEN if FOCAL empty
        if current is None:
            while open_list and open_list[0][2].pa_node in closed:
                heapq.heappop(open_list)
            if not open_list:
                break
            _, _, current = heapq.heappop(open_list)

        closed.add(current.pa_node)

        # Goal check
        if current.pa_node in final_nodes:
            path = []
            node = current
            while node is not None:
                path.append(node.pa_node)
                node = node.parent
            path.reverse()
            # lb = tracked g_min (minimum f in OPEN during search)
            # Don't recompute from OPEN after goal removal — that can overestimate
            return path, current.g_cost, g_min

        # Expand neighbors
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


# --- Main ECBS Algorithm ---

base_slow_ts = None
base_fast_ts = None


def ecbs(initial_pa_states, end_positions, formulas, agent_types, ap, w):
    """Heterogeneous ECBS with suboptimality bound w."""
    print("--- Heterogeneous ECBS(w={}) Initializing ---".format(w))

    num_agents = len(initial_pa_states)

    # Phase 1: Build per-agent PA graphs using type-specific TS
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

    # Phase 2: Initialize root CT node
    initial_solution = {}
    initial_cost = {}
    initial_lb = {}

    for i in range(num_agents):
        # Root: plan each agent independently (no other_paths)
        # Conflicts are resolved by CT branching, not at root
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

    # Phase 3: High-level ECBS search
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

        # Branch: create 2 child CT nodes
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
    """Converts paths from PA node tuples to (x, y, t) coordinates."""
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


# --- Main execution ---

if __name__ == '__main__':
    print("=== Heterogeneous ECBS Multi-Agent LTL Planning ===")
    import numpy as np
    np.random.seed(42)
    # 1. Agent configuration
    num_agents, start_positions, end_positions, formulas, agent_types = setup_agents()
    print("Configured {} agents: {} slow, {} fast".format(
        num_agents,
        sum(1 for t in agent_types if t == 'slow'),
        sum(1 for t in agent_types if t == 'fast')))

    # 2. File paths
    slow_graph_yaml_file = '/home/dylan/PycharmProjects/node_generation_simple_obsticle/sipp_graph_slow.yaml'
    fast_graph_yaml_file = '/home/dylan/PycharmProjects/node_generation_simple_obsticle/sipp_graph_fast.yaml'
    output_paths_yaml_file = '/home/dylan/PycharmProjects/pbs/robot_paths_heter_ecbs.yaml'
    output_solution_yaml_file = '/home/dylan/PycharmProjects/pbs/robot_paths_heter_ecbs_solution.yaml'

    w = 1  # Suboptimality bound

    # 3. Load both transition systems
    try:
        original_slow_ts = Ts.load(slow_graph_yaml_file)
        base_slow_ts = original_slow_ts
        print("Loaded slow TS with {} nodes and {} edges".format(
            original_slow_ts.g.number_of_nodes(), original_slow_ts.g.number_of_edges()))
    except IOError:
        print("Error: '{}' not found.".format(slow_graph_yaml_file))
        exit()

    try:
        original_fast_ts = Ts.load(fast_graph_yaml_file)
        base_fast_ts = original_fast_ts
        print("Loaded fast TS with {} nodes and {} edges".format(
            original_fast_ts.g.number_of_nodes(), original_fast_ts.g.number_of_edges()))
    except IOError:
        print("Error: '{}' not found.".format(fast_graph_yaml_file))
        exit()

    # 4. Set up TS properties for both systems
    print("Setting up TS properties...")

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

    ap = {'grey', 'blue', 'yellow', 'red', 'green'}
    print("Atomic propositions: {}".format(ap))

    # 5. Build initial PA states
    fsa_init = u'T0_init'
    initial_pa_states = []
    for pos in start_positions:
        ts_init = 'n_{}_{}_t0'.format(pos[0], pos[1])
        initial_pa_states.append((ts_init, fsa_init))

    print("Suboptimality bound w = {}".format(w))

    # 6. Run heterogeneous ECBS
    tic()
    solution = ecbs(initial_pa_states, end_positions, formulas, agent_types, ap, w)
    toc()

    if solution is None:
        print("\nHeterogeneous ECBS could not find a valid, conflict-free solution.")
    else:
        # 7. Save raw solution
        print("\n=== SUCCESS: Heterogeneous Solution Found! ===")
        for agent_id in sorted(solution.keys()):
            path = solution[agent_id]
            print("Agent {} ({}): Path length = {}".format(
                agent_id, agent_types[agent_id], len(path)))

        solution_list = [solution[i] for i in sorted(solution.keys())]
        with open(output_solution_yaml_file, 'w') as f:
            yaml.dump({'robot_paths': solution_list}, f, default_flow_style=False)

        # 8. Convert and save coordinate paths
        print("\nConverting paths to coordinates...")
        coordinate_paths = parse_paths_to_coords(solution_list, agent_types)

        output_data = {
            'agent_types': agent_types,
            'robot_paths': coordinate_paths
        }
        print("Saving {} paths to '{}'...".format(
            len(coordinate_paths), output_paths_yaml_file))
        with open(output_paths_yaml_file, 'w') as f:
            yaml.dump(output_data, f, default_flow_style=False)

    print("\n--- Heterogeneous Process Complete ---")