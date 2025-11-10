# ...existing code...
import os
import numpy as np
import matplotlib.pyplot as plt

# import hàm một cách an toàn khi chạy như module hoặc package
try:
    from .data_loader import load_data_file_matlab
except Exception:
    from data.data_loader import load_data_file_matlab


def make_path_in_data(fname):
    base = os.path.dirname(__file__)
    return os.path.join(base, 'real_data', fname)

# plot 2 đồ thị
# if __name__ == '__main__':
#     scan1_path = make_path_in_data("lidar_scan_1.txt")
#     scan2_path = make_path_in_data("lidar_scan_2.txt")

#     if not os.path.exists(scan1_path):
#         raise FileNotFoundError(f"File not found: {scan1_path}")

#     scan1 = load_data_file_matlab(scan1_path)
#     scan2 = load_data_file_matlab(scan2_path)

#     print(f"scan1 shape: {scan1.shape}")

#     # === Plot 2 scan cạnh nhau ===
#     fig, axes = plt.subplots(1, 2, figsize=(10, 5))
#     axes = axes.ravel()  # flatten mảng axes

#     # --- Scan 1 ---
#     if scan1.size:
#         axes[0].scatter(scan1[:, 0], scan1[:, 1], s=3, c='blue')
#     axes[0].set_title("Scan 1 (lidar_scan_1.txt)")
#     axes[0].set_xlabel("x (mm)")
#     axes[0].set_ylabel("y (mm)")
#     axes[0].set_aspect('equal', 'box')
#     axes[0].grid(True)

#     # --- Scan 2 ---
#     if scan2.size:
#         axes[1].scatter(scan2[:, 0], scan2[:, 1], s=3, c='green')
#     axes[1].set_title("Scan 2 (lidar_scan_2.txt)")
#     axes[1].set_xlabel("x (mm)")
#     axes[1].set_ylabel("y (mm)")
#     axes[1].set_aspect('equal', 'box')
#     axes[1].grid(True)

#     plt.tight_layout()
#     plt.show()
# # ...existing code...



#plot chỉ 1 đồ thị 
# ...existing code...
if __name__ == '__main__':
    scan1_path = make_path_in_data("lidar_scan_1.txt")

    if not os.path.exists(scan1_path):
        raise FileNotFoundError(f"File not found: {scan1_path}")

    scan1 = load_data_file_matlab(scan1_path)
    print(f"scan1 shape: {scan1.shape}")
    print(f"scan1 value: {scan1}")

    # === Plot chỉ scan 1 ===
    fig, ax = plt.subplots(1, 1, figsize=(10, 10))

    if scan1.size:
        ax.scatter(scan1[:, 0], scan1[:, 1], s=4, c='C0')
    ax.set_title("lidar_scan_1.txt")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_aspect('equal', 'box')
    ax.grid(True)

    plt.tight_layout()
    plt.show()
# ...existing code...