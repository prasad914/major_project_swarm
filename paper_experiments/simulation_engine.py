"""
simulation_engine.py
====================
Headless (no pygame) simulation engine extracted from Complete_simulation.py.
Supports three police movement strategies for comparative evaluation:
  1. 'proposed'  — Frontier-BFS exploration + greedy pursuit (the paper's algorithm)
  2. 'random'    — Pure random walk baseline
  3. 'bayesian'  — Bayesian occupancy-map pursuit (novel upgrade)

All strategies share the same maze, robber logic, and Cell/Player infrastructure.
"""

import numpy as np
import random
from numpy.random import choice
from collections import defaultdict

# ─────────────────────────────────────────────
# Core maze data structures (from original code)
# ─────────────────────────────────────────────

class Cell:
    def __init__(self, x, y):
        self.x, self.y = x, y
        self.walls = {'top': True, 'right': True, 'bottom': True, 'left': True}
        self.visited = False

    def check_cell(self, x, y, cols, rows, grid_cells):
        if x < 0 or x >= cols or y < 0 or y >= rows:
            return False
        return grid_cells[x + y * cols]

    def check_neighbors(self, cols, rows, grid_cells):
        neighbors = []
        for dx, dy in [(self.x, self.y-1), (self.x+1, self.y),
                       (self.x, self.y+1), (self.x-1, self.y)]:
            n = self.check_cell(dx, dy, cols, rows, grid_cells)
            if n and not n.visited:
                neighbors.append(n)
        return choice(neighbors) if neighbors else None


def remove_walls(current, nxt):
    dx = current.x - nxt.x
    if dx == 1:
        current.walls['left'] = False; nxt.walls['right'] = False
    elif dx == -1:
        current.walls['right'] = False; nxt.walls['left'] = False
    dy = current.y - nxt.y
    if dy == 1:
        current.walls['top'] = False; nxt.walls['bottom'] = False
    elif dy == -1:
        current.walls['bottom'] = False; nxt.walls['top'] = False


def generate_maze(cols, rows, loop_percent, seed=None):
    if seed is not None:
        np.random.seed(seed)
    grid = [Cell(c, r) for r in range(rows) for c in range(cols)]
    curr = grid[0]
    stack = []
    while True:
        curr.visited = True
        nxt = curr.check_neighbors(cols, rows, grid)
        if nxt:
            nxt.visited = True
            stack.append(curr)
            remove_walls(curr, nxt)
            curr = nxt
        elif stack:
            curr = stack.pop()
        else:
            break
    # add loops
    n_loops = int((loop_percent / 100) * cols * rows)
    for _ in range(n_loops):
        while True:
            cell = choice(grid)
            d = choice(['top', 'right', 'bottom', 'left'])
            opp = {'top': 'bottom', 'bottom': 'top', 'left': 'right', 'right': 'left'}
            nbr_xy = {'top': (cell.x, cell.y-1), 'bottom': (cell.x, cell.y+1),
                      'left': (cell.x-1, cell.y), 'right': (cell.x+1, cell.y)}
            nx, ny = nbr_xy[d]
            nbr = cell.check_cell(nx, ny, cols, rows, grid)
            if nbr and cell.walls[d] and nbr.walls[opp[d]]:
                cell.walls[d] = False
                nbr.walls[opp[d]] = False
                break
    for c in grid:
        c.visited = False
    return grid


# ─────────────────────────────────────────────
# Graph / BFS utilities (from original code)
# ─────────────────────────────────────────────

def build_map(mapped_cells, grid, cols):
    graph = {}
    for i in mapped_cells:
        nbrs = {}
        w = grid[i].walls
        if not w['top']    and (i - cols) in mapped_cells: nbrs[i - cols] = 'top'
        if not w['bottom'] and (i + cols) in mapped_cells: nbrs[i + cols] = 'bottom'
        if not w['left']   and (i - 1)    in mapped_cells: nbrs[i - 1]    = 'left'
        if not w['right']  and (i + 1)    in mapped_cells: nbrs[i + 1]    = 'right'
        graph[i] = nbrs
    return graph


def bfs_path(graph, start, goal):
    if start == goal:
        return [start]
    queue = [[start]]
    seen = {start}
    while queue:
        path = queue.pop(0)
        node = path[-1]
        for nbr in graph.get(node, {}):
            if nbr == goal:
                return path + [nbr]
            if nbr not in seen:
                seen.add(nbr)
                queue.append(path + [nbr])
    return []


def path_to_directions(path, graph):
    return [graph[path[i]][path[i+1]] for i in range(len(path)-1)]


def visible_cells_from(grid_num, grid, cols, rows):
    """Returns set of cells visible from grid_num in all 4 cardinal directions."""
    visible = set()
    r, c = divmod(grid_num, cols)
    # up
    for rr in range(r, -1, -1):
        idx = rr * cols + c
        visible.add(idx)
        if grid[idx].walls['top']:
            break
    # down
    for rr in range(r, rows):
        idx = rr * cols + c
        visible.add(idx)
        if grid[idx].walls['bottom']:
            break
    # left
    for cc in range(c, -1, -1):
        idx = r * cols + cc
        visible.add(idx)
        if grid[idx].walls['left']:
            break
    # right
    for cc in range(c, cols):
        idx = r * cols + cc
        visible.add(idx)
        if grid[idx].walls['right']:
            break
    return visible


def free_neighbors(grid_num, grid, cols, rows, occupied=None):
    """Returns list of (direction, cell_idx) for open walls not in occupied."""
    occupied = occupied or set()
    w = grid[grid_num].walls
    r, c = divmod(grid_num, cols)
    candidates = []
    if not w['top']    and r > 0:             candidates.append(('top',    grid_num - cols))
    if not w['bottom'] and r < rows - 1:      candidates.append(('bottom', grid_num + cols))
    if not w['left']   and c > 0:             candidates.append(('left',   grid_num - 1))
    if not w['right']  and c < cols - 1:      candidates.append(('right',  grid_num + 1))
    return [(d, idx) for d, idx in candidates if idx not in occupied]


# ─────────────────────────────────────────────
# Police movement strategies
# ─────────────────────────────────────────────

def _random_no_backtrack(grid_num, grid, cols, rows, prev_move, occupied):
    """Random walk that avoids immediate backtracking (Baseline 1)."""
    opp = {'top': 'bottom', 'bottom': 'top', 'left': 'right', 'right': 'left', None: None}
    options = free_neighbors(grid_num, grid, cols, rows, occupied)
    filtered = [(d, idx) for d, idx in options if d != opp.get(prev_move)]
    pool = filtered if filtered else options
    if not pool:
        return 'stop', grid_num
    d, idx = random.choice(pool)
    return d, idx


def _proposed_move(player_state, grid, cols, rows, occupied, mapped_cells,
                   police_map, robber_grid_num):
    """
    Original paper algorithm:
    1. If robber is visible → BFS shortest path to robber
    2. Else if unexplored frontier → BFS to nearest frontier cell
    3. Else → random walk
    """
    gn = player_state['grid_num']
    prev = player_state['prev_move']
    path = player_state['path']
    vis = visible_cells_from(gn, grid, cols, rows)

    # Follow existing path if valid
    if path:
        d = path[0]
        options = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
        if d in options:
            path.pop(0)
            next_idx = {'top': gn-cols,'bottom': gn+cols,
                        'left': gn-1,'right': gn+1}[d]
            return d, next_idx, path
        else:
            path.clear()

    # 1. Robber visible → pursue
    if robber_grid_num in vis and robber_grid_num != gn:
        pm = {k: v for k, v in police_map.items()
              if k not in occupied or k == gn or k == robber_grid_num}
        raw = bfs_path(pm, gn, robber_grid_num)
        if len(raw) > 1:
            dirs = path_to_directions(raw, pm)
            d = dirs[0]
            opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
            if d in opts:
                player_state['path'] = dirs[1:]
                nxt = raw[1]
                return d, nxt, dirs[1:]

    # 2. Frontier exploration
    visited = player_state['visited_cells']
    unvisited = set(mapped_cells) - visited - occupied
    if unvisited:
        best_path = None
        best_len = 9999
        for cell in unvisited:
            p = bfs_path(police_map, gn, cell)
            if 0 < len(p) < best_len:
                best_len = len(p)
                best_path = p
        if best_path and len(best_path) > 1:
            dirs = path_to_directions(best_path, police_map)
            d = dirs[0]
            opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
            if d in opts:
                player_state['path'] = dirs[1:]
                return d, best_path[1], dirs[1:]

    # 3. Random fallback
    d, nxt = _random_no_backtrack(gn, grid, cols, rows, prev, occupied)
    return d, nxt, []


def _bayesian_move(player_state, grid, cols, rows, occupied, mapped_cells,
                   police_map, robber_grid_num, prob_map, all_police_states):
    """
    NOVEL CONTRIBUTION — Bayesian Occupancy Pursuit:

    Maintains a probability distribution P(robber at cell c) over all
    mapped cells. Updates using:
      - Observation model: zero out cells visible to any police robot
        (confirmed empty), renormalize.
      - Motion model: diffuse probability to open neighbors each step
        (robber might have moved).
    Police move toward the MAP (Maximum A Posteriori) estimate of
    robber position via BFS. This gives formal probabilistic grounding.
    """
    gn = player_state['grid_num']
    prev = player_state['prev_move']
    path = player_state['path']

    # --- Update probability map ---
    # 1. Diffuse: robber could move to any open neighbor
    new_prob = defaultdict(float)
    total_mapped = set(mapped_cells) - occupied
    for cell in total_mapped:
        if cell not in prob_map:
            prob_map[cell] = 1.0 / max(len(total_mapped), 1)
        nbrs = [idx for _, idx in free_neighbors(cell, grid, cols, rows)]
        nbrs.append(cell)  # can stay
        spread = prob_map.get(cell, 0.0) / len(nbrs)
        for n in nbrs:
            if n in total_mapped:
                new_prob[n] += spread
    for k in total_mapped:
        prob_map[k] = new_prob.get(k, 1e-9)

    # 2. Observation: zero out all cells currently visible to ANY police robot
    for ps in all_police_states:
        vis = visible_cells_from(ps['grid_num'], grid, cols, rows)
        for vc in vis:
            prob_map[vc] = 1e-9

    # 3. If robber is directly visible, put all probability on its location
    vis_self = visible_cells_from(gn, grid, cols, rows)
    if robber_grid_num in vis_self:
        for k in prob_map:
            prob_map[k] = 1e-9
        prob_map[robber_grid_num] = 1.0

    # 4. Renormalize
    total = sum(prob_map.values())
    if total > 0:
        for k in prob_map:
            prob_map[k] /= total

    # --- Follow existing path if valid ---
    if path:
        d = path[0]
        opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
        if d in opts:
            path.pop(0)
            nxt = {'top': gn-cols,'bottom': gn+cols,
                   'left': gn-1,'right': gn+1}[d]
            return d, nxt, path, prob_map

    # --- Navigate to MAP estimate ---
    if prob_map:
        target = max((c for c in prob_map if c in police_map),
                     key=lambda c: prob_map.get(c, 0), default=None)
    else:
        target = None

    if target and target != gn:
        pm = {k: v for k, v in police_map.items()
              if k not in occupied or k == gn or k == target}
        raw = bfs_path(pm, gn, target)
        if len(raw) > 1:
            dirs = path_to_directions(raw, pm)
            d = dirs[0]
            opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
            if d in opts:
                player_state['path'] = dirs[1:]
                return d, raw[1], dirs[1:], prob_map

    # --- Explore unmapped cells (to reduce uncertainty) ---
    visited = player_state['visited_cells']
    unvisited = set(mapped_cells) - visited - occupied
    if unvisited:
        best_path = None
        best_len = 9999
        for cell in unvisited:
            p = bfs_path(police_map, gn, cell)
            if 0 < len(p) < best_len:
                best_len = len(p)
                best_path = p
        if best_path and len(best_path) > 1:
            dirs = path_to_directions(best_path, police_map)
            d = dirs[0]
            opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
            if d in opts:
                player_state['path'] = dirs[1:]
                return d, best_path[1], dirs[1:], prob_map

    # --- Random fallback ---
    d, nxt = _random_no_backtrack(gn, grid, cols, rows, prev, occupied)
    return d, nxt, [], prob_map


# ─────────────────────────────────────────────
# Robber movement (from original code, unchanged)
# ─────────────────────────────────────────────

def robber_move(robber_state, grid, cols, rows, occupied):
    gn = robber_state['grid_num']
    prev = robber_state['prev_move']
    vis = visible_cells_from(gn, grid, cols, rows)

    # Find which directions police are visible in
    police_dirs = set()
    for occ in occupied:
        if occ == gn:
            continue
        if occ in vis:
            r_r, r_c = divmod(gn, cols)
            o_r, o_c = divmod(occ, cols)
            if o_c == r_c and o_r < r_r:   police_dirs.add('top')
            elif o_c == r_c and o_r > r_r: police_dirs.add('bottom')
            elif o_r == r_r and o_c < r_c: police_dirs.add('left')
            elif o_r == r_r and o_c > r_c: police_dirs.add('right')

    options = free_neighbors(gn, grid, cols, rows, occupied)
    opp = {'top': 'bottom', 'bottom': 'top', 'left': 'right', 'right': 'left'}

    if police_dirs:
        # Avoid police direction and its opposite (don't run into police)
        escape = [(d, idx) for d, idx in options
                  if d not in police_dirs and d not in {opp[p] for p in police_dirs}]
        if not escape:
            escape = [(d, idx) for d, idx in options if d not in police_dirs]
        if escape:
            # Pick direction with most open space ahead
            best = max(escape,
                       key=lambda x: len(visible_cells_from(x[1], grid, cols, rows)))
            return best[0], best[1]

    # No police visible → random no-backtrack
    filtered = [(d, idx) for d, idx in options if d != opp.get(prev)]
    pool = filtered if filtered else options
    if not pool:
        return 'stop', gn
    d, idx = random.choice(pool)
    return d, idx


# ─────────────────────────────────────────────
# Single trial runner
# ─────────────────────────────────────────────

def run_trial(cols, rows, loop_percent, num_police, strategy, seed,
              max_steps=2000):
    """
    Run one headless trial.
    Returns dict with:
      - steps_to_capture (int or None if timeout)
      - map_coverage_over_time: list[(step, coverage_pct)]
      - capture_time_steps (int)
      - captured (bool)
    """
    grid = generate_maze(cols, rows, loop_percent, seed=seed)
    total_cells = cols * rows

    # Spawn positions — no overlap
    all_cells = list(range(total_cells))
    random.shuffle(all_cells)
    robber_pos = all_cells[0]
    police_positions = all_cells[1:num_police + 1]

    # Police state dicts
    police_states = []
    for pos in police_positions:
        police_states.append({
            'grid_num': pos,
            'prev_move': None,
            'path': [],
            'visited_cells': {pos},
        })

    robber_state = {'grid_num': robber_pos, 'prev_move': None}

    # Tracking
    mapped_cells = set(police_positions)
    police_visited = set(police_positions)
    robber_grid_num = -1  # unknown until seen

    prob_map = {}  # used by bayesian strategy

    coverage_log = []  # (step, pct)
    captured = False
    capture_step = None

    # Expand mapped cells to include visible cells from start
    for ps in police_states:
        mapped_cells |= visible_cells_from(ps['grid_num'], grid, cols, rows)
        police_visited.add(ps['grid_num'])

    for step in range(max_steps):
        occupied = {ps['grid_num'] for ps in police_states}
        occupied.add(robber_state['grid_num'])

        # Build police map over known cells
        police_map = build_map(mapped_cells, grid, cols)

        # Check visibility: any police sees robber?
        for ps in police_states:
            vis = visible_cells_from(ps['grid_num'], grid, cols, rows)
            if robber_state['grid_num'] in vis:
                robber_grid_num = robber_state['grid_num']

        # Move each police robot
        police_occupied = {ps['grid_num'] for ps in police_states}
        police_occupied.add(robber_state['grid_num'])

        for i, ps in enumerate(police_states):
            others = police_occupied - {ps['grid_num']}

            if strategy == 'random':
                d, nxt = _random_no_backtrack(
                    ps['grid_num'], grid, cols, rows, ps['prev_move'], others)
                if d != 'stop':
                    ps['grid_num'] = nxt
                    ps['prev_move'] = d

            elif strategy == 'proposed':
                d, nxt, new_path = _proposed_move(
                    ps, grid, cols, rows, others,
                    mapped_cells, police_map, robber_grid_num)
                if d != 'stop':
                    ps['grid_num'] = nxt
                    ps['prev_move'] = d
                    ps['path'] = new_path

            elif strategy == 'bayesian':
                d, nxt, new_path, prob_map = _bayesian_move(
                    ps, grid, cols, rows, others,
                    mapped_cells, police_map, robber_grid_num,
                    prob_map, police_states)
                if d != 'stop':
                    ps['grid_num'] = nxt
                    ps['prev_move'] = d
                    ps['path'] = new_path

            # Update maps
            ps['visited_cells'].add(ps['grid_num'])
            police_visited.add(ps['grid_num'])
            mapped_cells |= visible_cells_from(ps['grid_num'], grid, cols, rows)

        # Move robber
        r_occ = {ps['grid_num'] for ps in police_states}
        d_r, nxt_r = robber_move(robber_state, grid, cols, rows, r_occ)
        if d_r != 'stop':
            robber_state['grid_num'] = nxt_r
            robber_state['prev_move'] = d_r

        # Log coverage
        coverage_pct = len(police_visited) / total_cells * 100
        coverage_log.append((step, coverage_pct))

        # Check capture: any police adjacent to robber
        for ps in police_states:
            if ps['grid_num'] == robber_state['grid_num']:
                captured = True
                capture_step = step
                break
            # adjacent and visible
            vis = visible_cells_from(ps['grid_num'], grid, cols, rows)
            nbrs = {idx for _, idx in free_neighbors(ps['grid_num'], grid, cols, rows)}
            if robber_state['grid_num'] in nbrs:
                captured = True
                capture_step = step
                break

        if captured:
            break

    return {
        'captured': captured,
        'capture_step': capture_step if captured else max_steps,
        'coverage_log': coverage_log,
        'final_coverage': coverage_log[-1][1] if coverage_log else 0,
        'steps': step + 1,
    }
