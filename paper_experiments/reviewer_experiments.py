"""
reviewer_experiments.py
=======================
Runs the EFTP comparison (30 trials × 4 robot counts) and generates
the 4-strategy comparison figure (RWB, EFTP, FBP, BOP).

HOW TO RUN:
    cd ~/major_project/paper_experiments
    python3 reviewer_experiments.py

OUTPUT:
    results/eftp_results.csv
    results/figures/fig_eftp_comparison.png   ← 4-strategy boxplot
    results/figures/fig_eftp_comparison.pdf

RUNTIME: ~3-4 minutes
"""

import os, sys, csv, time
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from scipy import stats
import warnings
warnings.filterwarnings('ignore')

# ── Path setup ────────────────────────────────────────────────────────────────
SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.join(SCRIPT_DIR, 'results')
FIGURES_DIR = os.path.join(RESULTS_DIR, 'figures')
os.makedirs(FIGURES_DIR, exist_ok=True)
os.makedirs(RESULTS_DIR, exist_ok=True)
sys.path.insert(0, SCRIPT_DIR)

from simulation_engine import (
    run_trial, generate_maze, build_map, bfs_path, path_to_directions,
    visible_cells_from, free_neighbors, robber_move, _random_no_backtrack
)

print("✓ simulation_engine loaded")

# ── Constants ─────────────────────────────────────────────────────────────────
POLICE_CNTS = [1, 2, 3, 4]
N_TRIALS    = 30
STEP2SEC    = 0.8
MAX_STEPS   = 3000
COLS, ROWS  = 10, 10
LOOP_PCT    = 40

COLORS = {
    'random':   '#E07040',
    'eftp':     '#8E44AD',
    'proposed': '#2471A3',
    'bayesian': '#229954',
}
LABELS = {
    'random':   'Random Walk (RWB)',
    'eftp':     'Exploration-First-Then-Pursuit (EFTP)',
    'proposed': 'Frontier-BFS Pursuit (FBP)',
    'bayesian': 'Bayesian Occupancy Pursuit (BOP)',
}

# ── EFTP strategy ─────────────────────────────────────────────────────────────
def eftp_move(ps, grid, cols, rows, occupied,
              mapped_cells, police_map, robber_grid_num, exploration_complete):
    """
    EFTP (Burgard 2005-style): Phase 1 = full frontier exploration,
    Phase 2 = BFS pursuit. Never pursues during exploration.
    """
    gn   = ps['grid_num']
    prev = ps['prev_move']
    path = ps['path']
    visited = ps['visited_cells']

    # Follow existing path
    if path:
        d = path[0]
        opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
        if d in opts:
            path.pop(0)
            nxt = {'top': gn-cols, 'bottom': gn+cols,
                   'left': gn-1,   'right':  gn+1}[d]
            return d, nxt, path, exploration_complete

    unvisited = set(mapped_cells) - visited - occupied

    if not exploration_complete:
        if len(unvisited) == 0:
            exploration_complete = True       # switch to pursuit
        else:
            # Phase 1: pure frontier exploration
            best_path = None; best_len = 9999
            for cell in unvisited:
                p = bfs_path(police_map, gn, cell)
                if 0 < len(p) < best_len:
                    best_len = len(p); best_path = p
            if best_path and len(best_path) > 1:
                dirs = path_to_directions(best_path, police_map)
                d = dirs[0]
                opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
                if d in opts:
                    ps['path'] = dirs[1:]
                    return d, best_path[1], dirs[1:], exploration_complete
            d, nxt = _random_no_backtrack(gn, grid, cols, rows, prev, occupied)
            return d, nxt, [], exploration_complete

    # Phase 2: pure BFS pursuit
    if robber_grid_num != -1 and robber_grid_num in police_map:
        pm = {k: v for k, v in police_map.items()
              if k not in occupied or k == gn or k == robber_grid_num}
        raw = bfs_path(pm, gn, robber_grid_num)
        if len(raw) > 1:
            dirs = path_to_directions(raw, pm)
            d = dirs[0]
            opts = [dd for dd, _ in free_neighbors(gn, grid, cols, rows, occupied)]
            if d in opts:
                ps['path'] = dirs[1:]
                return d, raw[1], dirs[1:], exploration_complete

    d, nxt = _random_no_backtrack(gn, grid, cols, rows, prev, occupied)
    return d, nxt, [], exploration_complete


def run_eftp_trial(cols, rows, loop_percent, num_police, seed, max_steps=3000):
    """Run one EFTP trial."""
    import random as _random
    _random.seed(seed); np.random.seed(seed % (2**32))

    grid        = generate_maze(cols, rows, loop_percent, seed=seed)
    total_cells = cols * rows
    all_cells   = list(range(total_cells))
    _random.shuffle(all_cells)
    robber_pos      = all_cells[0]
    police_positions = all_cells[1:num_police + 1]

    police_states = [{'grid_num': p, 'prev_move': None,
                      'path': [], 'visited_cells': {p}}
                     for p in police_positions]
    robber_state  = {'grid_num': robber_pos, 'prev_move': None}

    mapped_cells    = set(police_positions)
    police_visited  = set(police_positions)
    robber_grid_num = -1
    eftp_flags      = [False] * num_police
    captured        = False
    capture_step    = None

    for ps in police_states:
        mapped_cells  |= visible_cells_from(ps['grid_num'], grid, cols, rows)
        police_visited.add(ps['grid_num'])

    for step in range(max_steps):
        occupied     = {ps['grid_num'] for ps in police_states}
        occupied.add(robber_state['grid_num'])
        police_map   = build_map(mapped_cells, grid, cols)

        for ps in police_states:
            if robber_state['grid_num'] in visible_cells_from(
                    ps['grid_num'], grid, cols, rows):
                robber_grid_num = robber_state['grid_num']

        police_occ = {ps['grid_num'] for ps in police_states}
        police_occ.add(robber_state['grid_num'])

        for i, ps in enumerate(police_states):
            others = police_occ - {ps['grid_num']}
            d, nxt, new_path, eftp_flags[i] = eftp_move(
                ps, grid, cols, rows, others,
                mapped_cells, police_map, robber_grid_num, eftp_flags[i])
            if d != 'stop':
                ps['grid_num']  = nxt
                ps['prev_move'] = d
                ps['path']      = new_path
            ps['visited_cells'].add(ps['grid_num'])
            police_visited.add(ps['grid_num'])
            mapped_cells |= visible_cells_from(ps['grid_num'], grid, cols, rows)

        r_occ = {ps['grid_num'] for ps in police_states}
        d_r, nxt_r = robber_move(robber_state, grid, cols, rows, r_occ)
        if d_r != 'stop':
            robber_state['grid_num']  = nxt_r
            robber_state['prev_move'] = d_r

        for ps in police_states:
            if ps['grid_num'] == robber_state['grid_num']:
                captured = True; capture_step = step; break
            nbrs = {idx for _, idx in free_neighbors(ps['grid_num'], grid, cols, rows)}
            if robber_state['grid_num'] in nbrs:
                captured = True; capture_step = step; break
        if captured:
            break

    return {'captured': captured,
            'capture_step': capture_step if captured else max_steps,
            'final_coverage': len(police_visited) / total_cells * 100}


# ── Run EFTP trials ───────────────────────────────────────────────────────────
EFTP_CSV = os.path.join(RESULTS_DIR, 'eftp_results.csv')

print("\n" + "="*55)
print("Running EFTP trials (30 trials × 4 robot counts)")
print("="*55)

eftp_rows = []
total = len(POLICE_CNTS) * N_TRIALS
done  = 0; t0 = time.time()

for n in POLICE_CNTS:
    times = []; captures = []
    for trial in range(N_TRIALS):
        seed = abs(trial * 137 + n * 31 + hash('eftp') % 1000) % 100000
        res  = run_eftp_trial(COLS, ROWS, LOOP_PCT, n, seed=seed, max_steps=MAX_STEPS)
        t_s  = res['capture_step'] * STEP2SEC
        eftp_rows.append({'strategy': 'eftp', 'num_police': n, 'trial': trial,
                          'captured': int(res['captured']), 'capture_s': round(t_s, 1)})
        times.append(t_s); captures.append(res['captured']); done += 1
        pct = 100 * done / total
        print(f"  [{pct:5.1f}%] N={n} trial={trial+1:2d}  "
              f"mean={np.mean(times):.0f}s  pcap={np.mean(captures):.2f}", end='\r')
    print(f"\n  ✓ N={n}: mean={np.mean(times):.1f}±{np.std(times,ddof=1):.1f}s  "
          f"pcap={np.mean(captures):.2f}")

with open(EFTP_CSV, 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=['strategy','num_police','trial','captured','capture_s'])
    w.writeheader(); w.writerows(eftp_rows)
print(f"\n✓ Saved → {EFTP_CSV}")

# ── Load existing 3-strategy data ─────────────────────────────────────────────
RAW_CSV = os.path.join(RESULTS_DIR, 'raw_results.csv')
existing = []
if os.path.exists(RAW_CSV):
    with open(RAW_CSV) as f:
        for r in csv.DictReader(f):
            existing.append({'strategy': r['strategy'], 'num_police': int(r['num_police']),
                             'captured': int(r['captured']),
                             'capture_s': float(r['capture_time_s'])})
    print(f"✓ Loaded {len(existing)} rows from raw_results.csv")
else:
    print("⚠ raw_results.csv not found — run:  python3 run_all_experiments.py --exp 3  first")

all_rows = existing + eftp_rows

def get(strat, n):
    return [r['capture_s'] for r in all_rows
            if r['strategy'] == strat and r['num_police'] == n]

# ── Print summary table ───────────────────────────────────────────────────────
print("\n" + "="*70)
print(f"{'Strategy':20} {'N=1':>12} {'N=2':>12} {'N=3':>12} {'N=4':>12}")
print("-"*70)
for strat in ['random','eftp','proposed','bayesian']:
    row = []
    for n in POLICE_CNTS:
        d = get(strat, n)
        if d: row.append(f"{np.mean(d):.0f}±{np.std(d,ddof=1):.0f}")
        else: row.append("—")
    print(f"{LABELS[strat][:20]:20} {row[0]:>12} {row[1]:>12} {row[2]:>12} {row[3]:>12}")
print("="*70)

# ── Wilcoxon: FBP vs EFTP ─────────────────────────────────────────────────────
print("\nFBP vs EFTP Wilcoxon p-values:")
for n in POLICE_CNTS:
    fbp  = get('proposed', n)
    eftp = get('eftp', n)
    if fbp and eftp:
        try:
            _, p = stats.wilcoxon(fbp, eftp)
            sig = '**' if p < 0.01 else ('*' if p < 0.05 else 'ns')
            print(f"  N={n}: p={p:.4f} {sig}")
        except Exception as e:
            print(f"  N={n}: {e}")

# ── Figure ────────────────────────────────────────────────────────────────────
plt.rcParams.update({
    'font.family':       'DejaVu Sans',
    'font.size':         9,
    'axes.titlesize':    10,
    'axes.titleweight':  'bold',
    'axes.labelsize':    9,
    'xtick.labelsize':   8.5,
    'ytick.labelsize':   8,
    'axes.spines.top':   False,
    'axes.spines.right': False,
    'axes.grid':         True,
    'grid.alpha':        0.25,
    'grid.linestyle':    '--',
    'grid.linewidth':    0.5,
})

STRATS    = ['random', 'eftp', 'proposed', 'bayesian']
POSITIONS = [1, 2, 3, 4]

fig, axes = plt.subplots(1, 4, figsize=(16, 5.8),
                          gridspec_kw={'wspace': 0.32})

eftp_x = POSITIONS[STRATS.index('eftp')]      # 2
fbp_x  = POSITIONS[STRATS.index('proposed')]  # 3
bop_x  = POSITIONS[STRATS.index('bayesian')]  # 4

def bracket(ax, x1, x2, y, dy, label,
            color='#8E44AD', fs=8.5, bold=False):
    ax.plot([x1, x1, x2, x2], [y, y+dy, y+dy, y],
            color=color, lw=1.1, clip_on=False)
    ax.text((x1+x2)/2, y+dy+25, label,
            ha='center', va='bottom', fontsize=fs,
            color=color, fontweight='bold' if bold else 'normal',
            clip_on=False)

for ax_i, (ax, n) in enumerate(zip(axes, [1, 2, 3, 4])):
    data   = [get(s, n) for s in STRATS]
    colors = [COLORS[s]  for s in STRATS]

    # Skip if no data
    if any(len(d) == 0 for d in data):
        ax.set_title(f'{n} Police {"Robot" if n==1 else "Robots"}\n(run exp 3 first)', pad=7)
        continue

    bp = ax.boxplot(
        data, positions=POSITIONS, widths=0.62,
        patch_artist=True, notch=False, showfliers=True,
        medianprops  = dict(color='white', linewidth=2.0),
        whiskerprops = dict(linewidth=1.0),
        capprops     = dict(linewidth=1.0),
        flierprops   = dict(marker='o', ms=3.5, alpha=0.40, linestyle='none'),
    )
    for patch, col in zip(bp['boxes'], colors):
        patch.set_facecolor(col); patch.set_alpha(0.72)
    for i, col in enumerate(colors):
        bp['whiskers'][2*i].set_color(col)
        bp['whiskers'][2*i+1].set_color(col)
        bp['caps'][2*i].set_color(col)
        bp['caps'][2*i+1].set_color(col)
        if i < len(bp['fliers']):
            bp['fliers'][i].set_markerfacecolor(col)
            bp['fliers'][i].set_markeredgecolor(col)

    # Significance brackets
    fbp_d  = get('proposed', n)
    eftp_d = get('eftp', n)
    try:
        _, p_fe = stats.wilcoxon(fbp_d, eftp_d)
        lbl_fe  = '**' if p_fe < 0.01 else ('*' if p_fe < 0.05 else 'ns')
    except:
        lbl_fe = 'ns'

    all_vals = [v for d in data for v in d]
    y_max    = max(all_vals) if all_vals else 2400
    bkt_y    = y_max * 0.97
    bkt_h    = y_max * 0.055

    if n < 4:
        bracket(ax, eftp_x, fbp_x, bkt_y, bkt_h, lbl_fe,
                color='#8E44AD', fs=8.5)
    else:
        # Upper bracket: FBP vs BOP
        fbp_d2 = get('proposed', n); bop_d = get('bayesian', n)
        try:
            _, p_fb = stats.wilcoxon(fbp_d2, bop_d)
            lbl_fb  = '**' if p_fb < 0.01 else ('*' if p_fb < 0.05 else 'ns')
        except:
            lbl_fb = 'ns'
        bracket(ax, fbp_x, bop_x, bkt_y + bkt_h * 1.8, bkt_h,
                lbl_fb, color='#555555', fs=8.0)
        # Lower bracket: FBP vs EFTP
        bracket(ax, eftp_x, fbp_x, bkt_y, bkt_h, lbl_fe,
                color='#8E44AD', fs=9.0, bold=(lbl_fe != 'ns'))
        ax.text((eftp_x + fbp_x) / 2, bkt_y - bkt_h * 0.9,
                'FBP vs EFTP', ha='center', va='top',
                fontsize=7.5, color='#8E44AD', style='italic')

    robot_str = 'Robot' if n == 1 else 'Robots'
    ax.set_title(f'{n} Police {robot_str}', pad=7)
    ax.set_xticks(POSITIONS)
    ax.set_xticklabels(['RWB', 'EFTP', 'FBP', 'BOP'],
                       rotation=0, ha='center')
    ax.set_xlim(0.35, 4.65)
    ax.tick_params(length=3)
    if ax_i == 0:
        ax.set_ylabel('Capture Time (s)', fontsize=9, labelpad=5)

# Legend
handles = [
    mpatches.Patch(facecolor=COLORS[s], alpha=0.75,
                   edgecolor='grey', lw=0.5, label=LABELS[s])
    for s in STRATS
]
fig.legend(handles=handles, loc='lower center', ncol=4,
           fontsize=8.5, frameon=True, framealpha=0.9,
           bbox_to_anchor=(0.5, -0.05),
           handlelength=1.6, handleheight=1.0,
           columnspacing=1.0, borderpad=0.6)

out_png = os.path.join(FIGURES_DIR, 'fig_eftp_comparison.png')
out_pdf = os.path.join(FIGURES_DIR, 'fig_eftp_comparison.pdf')
plt.savefig(out_png, dpi=300, bbox_inches='tight', facecolor='white')
plt.savefig(out_pdf,           bbox_inches='tight', facecolor='white')
print(f"\n✓ Figure saved → {out_png}")
print(f"✓ Figure saved → {out_pdf}")
print("\nDone.")
