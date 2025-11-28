"""
Simple test for Geometric Matching algorithm.
Use scan1 as global map and scan2 as local map.
Plot 2 subplots:
  (1) Raw scan data
  (2) The 4 matched points (pairs)
"""

import numpy as np
import sys
from pathlib import Path
import matplotlib.pyplot as plt

# Thêm đường dẫn tới thư mục cha để import module
sys.path.insert(0, str(Path(__file__).parent.parent))

from algorithms.src.geometric_matching import GeometricMatcher
from data import load_data_file

# --- Load data ---
scan1_path = "data/scan0.txt"   # Global map
scan2_path = "data/scan1.txt"   # Local map

global_points = load_data_file(scan1_path)
local_points = load_data_file(scan2_path)

# --- Initialize matcher ---
matcher = GeometricMatcher(
    distance_threshold=20.0,
    angle_threshold=5.0,
    max_combinations=6000
)

# --- Run matching ---
current_pos = (0.0, 0.0, 0.0)
print("=" * 60)
print("RUNNING GEOMETRIC MATCHING TEST")
print("=" * 60)

result = matcher.match(local_points, global_points, current_pos)

# --- Print result ---
if result:
    x_corr, y_corr, theta_corr = result
    print(f"\n✓ Matching SUCCESS!")
    print(f"  Corrected position: ({x_corr:.2f}, {y_corr:.2f}, {np.rad2deg(theta_corr):.2f}°)")
    print(f"  Correction applied: dx={x_corr:.2f} mm, dy={y_corr:.2f} mm, dtheta={np.rad2deg(theta_corr):.2f}°")
else:
    print("\n✗ Matching FAILED")
    exit(0)

# --- Extract matched points ---
matched_local = getattr(matcher, "matched_local_points", None)
matched_global = getattr(matcher, "matched_global_points", None)

# --- Plot results ---
fig, axs = plt.subplots(1, 2, figsize=(12, 6))
fig.suptitle("Geometric Matching Results", fontsize=14, fontweight='bold')

# --- Plot 1: raw scans ---
axs[0].scatter(global_points[:, 0], global_points[:, 1], s=10, c='blue', label='Global Map (scan1)')
axs[0].scatter(local_points[:, 0], local_points[:, 1], s=10, c='red', label='Local Map (scan2)')
axs[0].set_title("Raw Scans")
axs[0].axis('equal')
axs[0].legend()
axs[0].grid(True)

# --- Plot 2: matched pairs ---
axs[1].scatter(global_points[:, 0], global_points[:, 1], s=8, c='lightblue', label='Global Map')
axs[1].scatter(local_points[:, 0], local_points[:, 1], s=8, c='lightcoral', label='Local Map')
axs[1].set_title("Matched Point Pairs")
axs[1].axis('equal')
axs[1].grid(True)

# Vẽ cặp điểm tương ứng
if matched_local is not None and matched_global is not None:
    for i in range(4):
        p_local = matched_local[i]
        p_global = matched_global[i]
        axs[1].plot([p_local[0], p_global[0]], [p_local[1], p_global[1]], 'k--', lw=1)
        axs[1].scatter(p_local[0], p_local[1], c='red', s=30, edgecolor='k')
        axs[1].scatter(p_global[0], p_global[1], c='blue', s=30, edgecolor='k')

axs[1].legend()

plt.tight_layout()
plt.show()
