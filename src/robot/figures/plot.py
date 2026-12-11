"""Plot the official CSV results. Optional dependency: pip install matplotlib.
Run from src/robot: python figures/plot.py
"""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
with (HERE.parent / 'results' / 'phase.csv').open(encoding='utf-8', newline='') as f:
    rows = [r for r in csv.DictReader(f) if r['split'] == 'tuning']
widths = sorted({float(r['width']) for r in rows})
lds = sorted({float(r['lookahead']) for r in rows})
sources = sorted({r['path_source'] for r in rows}, reverse=True)
fig, axes = plt.subplots(1, len(sources), figsize=(6 * len(sources), 4), squeeze=False)
for ax, source in zip(axes[0], sources):
    values = np.array([[sum(int(r['success']) for r in rows if r['path_source'] == source
                           and float(r['width']) == w and float(r['lookahead']) == ld)
                        for ld in lds] for w in widths])
    im = ax.imshow(values, origin='lower', vmin=0, vmax=5, cmap='YlGnBu', aspect='auto')
    ax.set(xticks=range(len(lds)), xticklabels=lds, yticks=range(len(widths)), yticklabels=widths,
           xlabel='Look-ahead (m)', ylabel='Corridor width W (m)', title=source + ' | v_ref = 0.6 m/s')
    for i in range(len(widths)):
        for j in range(len(lds)):
            ax.text(j, i, str(values[i,j]), ha='center', va='center', color='white' if values[i,j] >= 4 else 'black')
fig.colorbar(im, ax=axes.ravel().tolist(), label='Goal count / 5 tuning seeds', shrink=0.85)
fig.savefig(HERE / 'phase.png', dpi=150, bbox_inches='tight')
plt.close(fig)
