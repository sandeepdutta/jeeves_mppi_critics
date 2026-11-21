#!/usr/bin/env python3
# Copyright (c) 2026 Sandeep Dutta
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Draw docs/images/narrow_passage_target_line.svg (a PNG too with --png).

Shows how NarrowPassageCritic builds its target line in global-plan mode. The geometry follows
NarrowPassageCritic::findGlobalZone(): for every plan point at distance d before the passage
entry, the straight point on the entry axis at the same distance, the blend weight
b = clamp(1 - (d - straight_lead_in) / lead_in_blend, 0, 1), the target point
b * straight + (1 - b) * plan, the target yaw moved from the plan's direction to the entry axis
by b, and the weight ramp 1 - d / approach_distance; then the passage at weight 1 and the exit
straight on the exit axis at weight 1 for exit_distance, followed by one point of weight 0.
"""

import math
import os
import re
import sys

from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Rectangle
import matplotlib.pyplot as plt
import numpy as np

INK, INK2, MUTED = '#1b2122', '#4a5456', '#8a9496'
WALL, PLAN, SURF = '#b9c1bf', '#7d8789', '#ffffff'
# Sequential ramp for the weight (0 -> 1): one hue, light to dark.
RAMP = LinearSegmentedColormap.from_list(
    'weight', ['#cfe9e4', '#6fbfb2', '#1f8a7c', '#0b4f47'])
BOX = {'boxstyle': 'round,pad=0.25', 'fc': SURF, 'ec': 'none', 'alpha': 0.95}
LEADER = {'arrowstyle': '-', 'color': INK2, 'lw': 0.8}

STEP = 0.025          # target point spacing, m
PASSAGE_LEN = 0.40    # narrow stretch along x, m (entry at x = 0)
GAP = 0.60            # free width of the passage, m
EXIT = 0.40           # exit_distance, m


def plan_points():
    """Return a plan bending into the passage: the part before the entry and the part after."""
    xs = np.arange(-1.5, 0.0 + 1e-9, 0.01)
    # Off to one side and turning in: the plan joins the entry axis about 0.4 m before the entry.
    ys = -0.24 * (1.0 / (1.0 + np.exp((xs + 0.72) / 0.13)))
    pre = np.c_[xs, ys]
    xt = np.arange(0.0, PASSAGE_LEN + 0.6, 0.01)
    through = np.c_[xt, np.zeros(len(xt))]
    return pre, through


def angle_diff(a, b):
    """Return a - b wrapped to [-pi, pi)."""
    d = math.fmod(a - b + math.pi, 2 * math.pi)
    if d < 0:
        d += 2 * math.pi
    return d - math.pi


def blend_weight(d, straight, blend, approach):
    """Return b for a lead-in point at distance d along the plan before the entry."""
    if straight >= approach:
        return 1.0
    if blend <= 1e-3:
        return float(d <= straight)
    return min(1.0, max(0.0, 1.0 - (d - straight) / blend))


def target_line(pre, approach, straight, blend):
    """Return lead-in, passage and exit as lists of (x, y, yaw, ramp, d, b)."""
    # Distance along the plan back from the entry.
    seg = np.hypot(np.diff(pre[:, 0]), np.diff(pre[:, 1]))
    s_from_entry = np.r_[np.cumsum(seg[::-1])[::-1], 0.0]
    ex, ey, ain = 0.0, 0.0, 0.0  # entry point and entry axis (+x)
    lead = []
    for d in np.arange(approach, 1e-3, -STEP):
        i = int(np.argmin(np.abs(s_from_entry - d)))
        lx, ly = pre[i]
        # The plan's direction smoothed over +-0.15 m.
        j0, j1 = max(i - 15, 0), min(i + 15, len(pre) - 1)
        pyaw = math.atan2(pre[j1, 1] - pre[j0, 1], pre[j1, 0] - pre[j0, 0])
        b = blend_weight(d, straight, blend, approach)
        sx, sy = ex - math.cos(ain) * d, ey - math.sin(ain) * d
        lead.append((b * sx + (1 - b) * lx, b * sy + (1 - b) * ly,
                     pyaw + b * angle_diff(ain, pyaw), 1.0 - d / approach, d, b))
    passage = [(x, 0.0, 0.0, 1.0, None, None)
               for x in np.arange(0.0, PASSAGE_LEN + 1e-9, STEP)]
    exit_ = [(PASSAGE_LEN + d, 0.0, 0.0, 1.0 if d <= EXIT else 0.0, None, None)
             for d in np.arange(STEP, EXIT + STEP + 1e-9, STEP)]
    return lead, passage, exit_


def bracket(ax, x0, x1, label, y):
    """Draw a labelled bracket under (y < 0) or over (y > 0) the line, from x0 to x1."""
    tick = 0.03 if y < 0 else -0.03
    ax.plot([x0, x0, x1, x1], [y + tick, y, y, y + tick], color=INK2, lw=1.0, zorder=3)
    if y > 0:
        ty, va = y + 0.04, 'bottom'
    else:
        ty, va = y - 0.04, 'top'
    ax.text(0.5 * (x0 + x1), ty, label, ha='center', va=va, fontsize=8.3, color=INK,
            linespacing=1.25, zorder=8)


def draw(ax, approach, straight, blend, title):
    """Draw one panel; return the target line's LineCollection (for the colour scale)."""
    pre, through = plan_points()
    lead, passage, exit_ = target_line(pre, approach, straight, blend)
    # Walls of the passage, x 0 .. PASSAGE_LEN, and its entry.
    for y0 in (GAP / 2, -GAP / 2 - 0.30):
        ax.add_patch(Rectangle((0.0, y0), PASSAGE_LEN, 0.30, fc=WALL, ec='none', zorder=1))
    for yw in (GAP / 2 + 0.15, -GAP / 2 - 0.15):
        ax.text(PASSAGE_LEN / 2, yw, 'wall', ha='center', va='center', color=INK2,
                fontsize=8.5, zorder=2)
    ax.plot([0.0, 0.0], [-GAP / 2, GAP / 2], color=MUTED, lw=0.8, ls=':', zorder=1)
    ax.text(0.0, GAP / 2 + 0.36, 'entry', ha='center', va='bottom', fontsize=8.5, color=INK2,
            zorder=8)
    # Global plan.
    plan = np.r_[pre, through]
    ax.plot(plan[:, 0], plan[:, 1], color=PLAN, lw=1.3, ls=(0, (4, 3)), zorder=2)
    # Target line coloured by weight.
    line = lead + passage + exit_
    xy = np.array([(p[0], p[1]) for p in line])
    w = np.array([p[3] for p in line])
    segs = np.stack([xy[:-1], xy[1:]], axis=1)
    lc = LineCollection(segs, cmap=RAMP, norm=plt.Normalize(0, 1), linewidths=4.0,
                        capstyle='round', zorder=4)
    lc.set_array(0.5 * (w[:-1] + w[1:]))
    ax.add_collection(lc)
    # Target heading arrows along the lead-in.
    for k in range(0, len(lead), 4):
        x, y, yaw = lead[k][0], lead[k][1], lead[k][2]
        ax.annotate('', xy=(x + 0.09 * math.cos(yaw), y + 0.09 * math.sin(yaw)), xytext=(x, y),
                    zorder=6,
                    arrowprops={'arrowstyle': '-|>', 'color': INK, 'lw': 1.1,
                                'mutation_scale': 8})
    # The weight-0 point after the exit.
    ax.plot([exit_[-1][0]], [exit_[-1][1]], 'o', ms=5, mfc=SURF, mec=INK2, mew=1.2, zorder=7)
    ax.annotate('weight 0', xy=(exit_[-1][0], 0.0), xytext=(exit_[-1][0] + 0.03, 0.2),
                fontsize=8.3, color=INK, ha='center', zorder=8, bbox=BOX, arrowprops=LEADER)
    # Under the line: lead-in, passage, exit.
    x_far = lead[0][0]
    yb = -0.70
    bracket(ax, x_far, 0.0,
            'lead-in = approach_distance (%.1f m)\nweight 0 → 1' % approach, yb)
    bracket(ax, 0.0, PASSAGE_LEN, 'passage\nweight 1', yb)
    bracket(ax, PASSAGE_LEN, PASSAGE_LEN + EXIT, 'exit_distance\nweight 1', yb)
    if straight < approach:
        # Over the line: the straight part, the blend and the plan's own points (along the plan).
        k_s = min(range(len(lead)), key=lambda k: abs(lead[k][4] - straight))
        k_b = min(range(len(lead)), key=lambda k: abs(lead[k][4] - (straight + blend)))
        xs_, xb_ = lead[k_s][0], lead[k_b][0]
        yt = 0.14
        bracket(ax, xs_, 0.0, 'straight_lead_in\nb = 1', yt)
        bracket(ax, xb_, xs_, 'lead_in_blend\n0 < b < 1', yt)
        bracket(ax, x_far, xb_, "plan's points\nb = 0", yt)
        for xv in (xs_, xb_):
            ax.plot([xv, xv], [-0.45, yt], color=MUTED, lw=0.7, ls=':', zorder=1)
        km = (k_s + k_b) // 2
        ax.annotate('target point = b · straight + (1 − b) · plan\n'
                    'target heading turns from the plan’s\n'
                    'direction to the entry axis by the same b',
                    xy=(lead[km][0], lead[km][1]), xytext=(-1.38, -0.5), fontsize=8.3,
                    color=INK, va='center', zorder=8, bbox=BOX, arrowprops=LEADER)
    else:
        ax.annotate('the whole lead-in lies straight on the entry axis,\n'
                    'off the plan where the plan bends before the entry',
                    xy=(lead[len(lead) // 4][0], 0.0), xytext=(-1.38, 0.36), fontsize=8.3,
                    color=INK, va='center', zorder=8, bbox=BOX, arrowprops=LEADER)
    ax.set_title(title, loc='left', fontsize=10, color=INK, pad=4)
    ax.set_xlim(-1.42, 0.95)
    ax.set_ylim(-0.98, 0.78)
    ax.set_aspect('equal')
    ax.axis('off')
    return lc


def main():
    """Draw both panels and write the SVG next to this script (and a PNG with --png)."""
    plt.switch_backend('Agg')
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'text.color': INK})
    fig, axes = plt.subplots(2, 1, figsize=(7.8, 11.2), facecolor=SURF)
    draw(axes[0], approach=0.7, straight=1.2, blend=0.3,
         title='Defaults: approach_distance 0.7 m, straight_lead_in 1.2 m')
    lc = draw(axes[1], approach=1.2, straight=0.5, blend=0.3,
              title='approach_distance 1.2 m, straight_lead_in 0.5 m, lead_in_blend 0.3 m')
    # Shared legend and weight scale.
    handles = [plt.Line2D([], [], color=PLAN, lw=1.3, ls=(0, (4, 3)), label='global plan'),
               plt.Line2D([], [], color=RAMP(0.75), lw=4, label='target line (colour = weight)'),
               plt.Line2D([], [], color=INK, lw=0, marker=r'$\rightarrow$', ms=12,
                          label='target heading')]
    fig.legend(handles=handles, loc='lower left', bbox_to_anchor=(0.03, 0.035), ncol=3,
               frameon=False, fontsize=8.5)
    cax = fig.add_axes([0.06, 0.03, 0.35, 0.008])
    cb = fig.colorbar(lc, cax=cax, orientation='horizontal')
    cb.set_ticks([0, 0.5, 1])
    fig.text(0.43, 0.034, 'target line weight (ramp)', fontsize=8.5, color=INK, va='center')
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=8, colors=INK2)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.97, bottom=0.08, hspace=0.06)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       'narrow_passage_target_line.svg')
    fig.savefig(out, facecolor=SURF, metadata={'Date': None})
    # Drop the DOCTYPE (not needed by browsers, and some hosts reject SVGs with DTDs).
    with open(out) as f:
        svg = f.read()
    svg = re.sub(r'<!DOCTYPE[^>]*>\s*', '', svg, count=1)
    with open(out, 'w') as f:
        f.write(svg)
    if '--png' in sys.argv[1:]:
        fig.savefig(out[:-4] + '.png', facecolor=SURF, dpi=110)
    print('wrote', out)


if __name__ == '__main__':
    main()
