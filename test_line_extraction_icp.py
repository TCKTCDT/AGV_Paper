"""
TEST: LINE EXTRACTION + ICP POINT-TO-LINE MATCHING

Mục đích:
    Test tích hợp giữa thuật toán Line Extraction và ICP Point-to-Line Matching
    
Quy trình:
    1. Load dữ liệu LiDAR từ 2 scans (scan10 và scan11)
    2. Thực hiện Line Extraction trên Global Scan (scan10) để tạo global map
    3. Chuyển đổi Local Scan (scan11) sang tọa độ Cartesian
    4. Sử dụng ICP Point-to-Line để align local scan với global map
    5. Visualization kết quả
    
Input:
    - scan10.txt: Global/Reference scan (để tạo global map lines)
    - scan11.txt: Local/Current scan (để align với global map)
    
Output:
    - Final pose sau ICP: [x, y, theta]
    - Error history qua các iterations
    - Visualizations: line extraction results, before/after ICP alignment
    
Thuật toán:
    - Line Extraction: Cho et al. (2018) - seed segment detection and growing
    - ICP Point-to-Line: Cho et al. (2018) - least square method
"""

import sys
import os
import numpy as np
import matplotlib.pyplot as plt

# Add parent directory to path
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from data.data_loader import load_data_file
from algorithms.src.line_extraction import LineExtraction
from algorithms.src.icp_point2line_ver2 import Point2Line_ICP


def extract_lines_from_scan(scan_data, robot_position=np.array([0, 0])):
    """
    Trích xuất line segments từ dữ liệu scan
    
    Args:
        scan_data: Nx2 array [angle(degrees), distance(mm)]
        robot_position: vị trí robot [x, y]
    
    Returns:
        line_segments: List of line segment dictionaries
        line_endpoints: List of line endpoint dictionaries
        cartesian_points: Nx2 array of Cartesian points
    """
    # Khởi tạo LineExtraction
    line_extractor = LineExtraction()
    
    # Chuyển đổi data: angle (degrees) và distance (mm)
    angles_deg = scan_data[:, 0]
    distances = scan_data[:, 1]
    angles_rad = np.deg2rad(angles_deg)
    
    # Thêm dữ liệu vào line extractor
    line_extractor.list_lidar_points([distances, angles_rad, robot_position])
    
    print(f"  - Tổng số điểm: {len(line_extractor.LASERPOINTS)}")
    
    # Detect seed segments
    seed_segments = line_extractor.detect_seed_segment(robot_position, start_index=0)
    print(f"  - Tìm thấy {len(seed_segments)} seed segments")
    
    if len(seed_segments) == 0:
        return [], [], line_extractor.LASERPOINTS
    
    # Grow seed segments thành line segments
    for seed in seed_segments:
        line_extractor.seed_segment_growing(seed)
    
    print(f"  - Đã grow thành {len(line_extractor.LINE_SEGMENTS)} line segments")
    
    # Xử lý overlap regions
    if len(line_extractor.LINE_SEGMENTS) > 1:
        line_extractor.overlap_region_processing(len(line_extractor.LINE_SEGMENTS))
        print(f"  - Sau xử lý overlap: {len(line_extractor.LINE_SEGMENTS)} segments")
    
    # Merge adjacent lines
    line_extractor.merge_adjacent_lines()
    print(f"  - Sau merge: {len(line_extractor.LINE_SEGMENTS)} segments")
    
    # Filter short segments
    line_extractor.filter_short_segments()
    print(f"  - Sau filter: {len(line_extractor.LINE_SEGMENTS)} segments cuối cùng")
    
    # Generate line endpoints
    line_endpoints = line_extractor.generate()
    
    return line_extractor.LINE_SEGMENTS, line_endpoints, line_extractor.LASERPOINTS


def polar_to_cartesian(data):
    """
    Chuyển đổi từ tọa độ cực (angle, distance) sang Cartesian (x, y)
    
    Args:
        data: Nx2 array [angle(degrees), distance(mm)]
    
    Returns:
        Nx2 array [x, y]
    """
    angles_deg = data[:, 0]
    distances = data[:, 1]
    angles_rad = np.deg2rad(angles_deg)
    
    x = distances * np.cos(angles_rad)
    y = distances * np.sin(angles_rad)
    
    return np.column_stack((x, y))


def main():
    # Đường dẫn tới các file data
    scan10_path = r"/home/trongchan/Documents/Boidao/AGV_Paper/data/static_data/scan10.txt"
    scan11_path = r"/home/trongchan/Documents/Boidao/AGV_Paper/data/static_data/scan11.txt"
    
    print("=" * 80)
    print("TEST: LINE EXTRACTION + ICP POINT-TO-LINE MATCHING")
    print("=" * 80)
    
    # ========== BƯỚC 1: LOAD DỮ LIỆU ==========
    print("\n[BƯỚC 1] Load dữ liệu từ file...")
    
    # Load data từ scan10.txt (global/reference scan)
    data_scan10 = load_data_file(scan10_path)
    print(f"  ✓ Đã load {len(data_scan10)} điểm từ scan10.txt (Global/Reference)")
    
    # Load data từ scan11.txt (local/current scan)
    data_scan11 = load_data_file(scan11_path)
    print(f"  ✓ Đã load {len(data_scan11)} điểm từ scan11.txt (Local/Current)")
    
    # ========== BƯỚC 2: LINE EXTRACTION TRÊN GLOBAL SCAN (SCAN10) ==========
    print("\n[BƯỚC 2] Line Extraction trên Global Scan (scan10)...")
    
    robot_position_global = np.array([0.0, 0.0])
    global_lines, global_endpoints, global_points = extract_lines_from_scan(
        data_scan10, robot_position_global
    )
    
    if len(global_lines) == 0:
        print("  ❌ Không tìm thấy line segments trong global scan!")
        return
    
    print(f"\n  📊 Thông tin Global Line Segments:")
    for i, line in enumerate(global_lines):
        p1, p2 = line['p1'], line['p2']
        length = np.linalg.norm(p2 - p1)
        print(f"     Line {i+1}: {line['number_of_points']} points, length={length:.1f}mm")
        print(f"             p1=({p1[0]:.1f}, {p1[1]:.1f}), p2=({p2[0]:.1f}, {p2[1]:.1f})")
    
    # ========== BƯỚC 3: CHUYỂN ĐỔI LOCAL SCAN (SCAN11) SANG CARTESIAN ==========
    print("\n[BƯỚC 3] Chuyển đổi Local Scan (scan11) sang Cartesian...")
    
    local_points = polar_to_cartesian(data_scan11)
    print(f"  ✓ Đã chuyển đổi {len(local_points)} điểm sang tọa độ Cartesian")
    
    # ========== BƯỚC 4: ICP POINT-TO-LINE MATCHING ==========
    print("\n[BƯỚC 4] Thực hiện ICP Point-to-Line Matching...")
    
    # Khởi tạo ICP với parameters từ paper
    icp = Point2Line_ICP(
        max_iterations=20,           # Maximum iterations
        distance_threshold=200.0,     # 200mm threshold cho point-to-line pairing
        convergence_threshold=1e-4    # Convergence criterion
    )
    
    # Tạo initial pose với một sai số nhỏ để test ICP
    # Giả sử có sai số: 50mm dịch chuyển x, 30mm dịch chuyển y, 5 độ xoay
    initial_pose = np.array([50.0, 30.0, np.deg2rad(5.0)])  # [x(mm), y(mm), theta(rad)]
    
    print(f"\n  Initial Pose:")
    print(f"    - Translation: x={initial_pose[0]:.1f}mm, y={initial_pose[1]:.1f}mm")
    print(f"    - Rotation: θ={np.rad2deg(initial_pose[2]):.2f}°")
    print(f"\n  Đang chạy ICP algorithm...")
    
    # Thực hiện ICP matching
    final_pose, aligned_points, error_history = icp.align(
        local_points=local_points,
        global_lines=global_lines,
        initial_pose=initial_pose
    )
    
    # In kết quả
    print(f"\n  📊 Kết quả ICP Matching:")
    print(f"    - Số iterations: {len(error_history)}")
    print(f"    - Initial pose: x={initial_pose[0]:.1f}mm, y={initial_pose[1]:.1f}mm, θ={np.rad2deg(initial_pose[2]):.2f}°")
    print(f"    - Final pose:   x={final_pose[0]:.1f}mm, y={final_pose[1]:.1f}mm, θ={np.rad2deg(final_pose[2]):.2f}°")
    print(f"    - Pose correction: Δx={final_pose[0]-initial_pose[0]:.1f}mm, "
          f"Δy={final_pose[1]-initial_pose[1]:.1f}mm, "
          f"Δθ={np.rad2deg(final_pose[2]-initial_pose[2]):.2f}°")
    print(f"    - Initial error: {error_history[0]:.2f}mm")
    print(f"    - Final error:   {error_history[-1]:.2f}mm")
    print(f"    - Error reduction: {error_history[0] - error_history[-1]:.2f}mm "
          f"({100*(error_history[0]-error_history[-1])/error_history[0]:.1f}%)")
    print(f"    - Số matched pairs: {len(icp.get_matched_pairs())}")
    
    # In error history
    print(f"\n  📈 Error History:")
    for i, err in enumerate(error_history):
        print(f"     Iteration {i+1}: {err:.3f}mm")
    
    # ========== BƯỚC 5: VISUALIZATION ==========
    print("\n[BƯỚC 5] Visualization...")
    
    # Tạo figure với 4 subplots
    fig = plt.figure(figsize=(20, 10))
    
    # Subplot 1: Global Line Extraction Results
    ax1 = plt.subplot(2, 2, 1)
    ax1.scatter(global_points[:, 0], global_points[:, 1], 
                c='lightgray', s=2, alpha=0.4, label='Global scan points')
    
    # Vẽ các line segments với màu khác nhau
    colors = plt.cm.rainbow(np.linspace(0, 1, len(global_lines)))
    for i, line in enumerate(global_lines):
        if 'p1' in line and 'p2' in line:
            p1 = line['p1']
            p2 = line['p2']
            ax1.plot([p1[0], p2[0]], [p1[1], p2[1]], 
                    c=colors[i], linewidth=3, label=f'Line {i+1}')
            # Vẽ endpoints
            ax1.scatter([p1[0], p2[0]], [p1[1], p2[1]], 
                       c=[colors[i]], s=50, marker='o', edgecolors='black', linewidths=1.5)
    
    ax1.set_xlabel('X (mm)', fontsize=10)
    ax1.set_ylabel('Y (mm)', fontsize=10)
    ax1.set_title('Global Scan - Line Extraction Results', fontsize=12, fontweight='bold')
    ax1.axis('equal')
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc='best', fontsize=8)
    
    # Subplot 2: Local scan before ICP
    ax2 = plt.subplot(2, 2, 2)
    ax2.scatter(global_points[:, 0], global_points[:, 1], 
                c='blue', s=2, alpha=0.2, label='Global scan')
    ax2.scatter(local_points[:, 0], local_points[:, 1], 
                c='red', s=2, alpha=0.4, label='Local scan (original)')
    
    # Vẽ global lines
    for line in global_lines:
        if 'p1' in line and 'p2' in line:
            p1, p2 = line['p1'], line['p2']
            ax2.plot([p1[0], p2[0]], [p1[1], p2[1]], 
                    'g-', linewidth=2, alpha=0.6)
    
    ax2.set_xlabel('X (mm)', fontsize=10)
    ax2.set_ylabel('Y (mm)', fontsize=10)
    ax2.set_title('Before ICP - Local vs Global', fontsize=12, fontweight='bold')
    ax2.axis('equal')
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc='best', fontsize=9)
    
    # Subplot 3: Local scan with initial pose
    ax3 = plt.subplot(2, 2, 3)
    ax3.scatter(global_points[:, 0], global_points[:, 1], 
                c='blue', s=2, alpha=0.2, label='Global scan')
    
    # Transform local với initial pose
    initial_transformed = Point2Line_ICP.transform_points(
        local_points, initial_pose[0], initial_pose[1], initial_pose[2])
    ax3.scatter(initial_transformed[:, 0], initial_transformed[:, 1], 
                c='orange', s=2, alpha=0.4, label=f'Local (initial pose)')
    
    # Vẽ global lines
    for line in global_lines:
        if 'p1' in line and 'p2' in line:
            p1, p2 = line['p1'], line['p2']
            ax3.plot([p1[0], p2[0]], [p1[1], p2[1]], 
                    'g-', linewidth=2, alpha=0.6, label='Global lines')
            break  # Label once
    
    for line in global_lines[1:]:
        if 'p1' in line and 'p2' in line:
            p1, p2 = line['p1'], line['p2']
            ax3.plot([p1[0], p2[0]], [p1[1], p2[1]], 
                    'g-', linewidth=2, alpha=0.6)
    
    ax3.set_xlabel('X (mm)', fontsize=10)
    ax3.set_ylabel('Y (mm)', fontsize=10)
    ax3.set_title(f'Initial Pose (Δx={initial_pose[0]:.1f}, Δy={initial_pose[1]:.1f}, Δθ={np.rad2deg(initial_pose[2]):.1f}°)', 
                  fontsize=12, fontweight='bold')
    ax3.axis('equal')
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc='best', fontsize=9)
    
    # Subplot 4: After ICP with matched pairs
    ax4 = plt.subplot(2, 2, 4)
    ax4.scatter(global_points[:, 0], global_points[:, 1], 
                c='blue', s=2, alpha=0.2, label='Global scan')
    
    # Transform local với final pose
    ax4.scatter(aligned_points[:, 0], aligned_points[:, 1], 
                c='green', s=2, alpha=0.5, label='Local scan (aligned)')
    
    # Vẽ global lines
    for line in global_lines:
        if 'p1' in line and 'p2' in line:
            p1, p2 = line['p1'], line['p2']
            ax4.plot([p1[0], p2[0]], [p1[1], p2[1]], 
                    'r-', linewidth=2, alpha=0.7, label='Global lines')
            break  # Label once
    
    for line in global_lines[1:]:
        if 'p1' in line and 'p2' in line:
            p1, p2 = line['p1'], line['p2']
            ax4.plot([p1[0], p2[0]], [p1[1], p2[1]], 
                    'r-', linewidth=2, alpha=0.7)
    
    # Vẽ matched pairs (tối đa 100 pairs)
    matched_pairs = icp.get_matched_pairs()
    num_pairs_to_show = min(100, len(matched_pairs))
    for i, (lp, ip, normal) in enumerate(matched_pairs[:num_pairs_to_show]):
        if i == 0:
            ax4.plot([lp[0], ip[0]], [lp[1], ip[1]], 
                    'y-', linewidth=0.5, alpha=0.4, label=f'Matched pairs (n={len(matched_pairs)})')
        else:
            ax4.plot([lp[0], ip[0]], [lp[1], ip[1]], 
                    'y-', linewidth=0.5, alpha=0.4)
    
    ax4.set_xlabel('X (mm)', fontsize=10)
    ax4.set_ylabel('Y (mm)', fontsize=10)
    ax4.set_title(f'After ICP (Error: {error_history[-1]:.2f}mm, Iterations: {len(error_history)})', 
                  fontsize=12, fontweight='bold')
    ax4.axis('equal')
    ax4.grid(True, alpha=0.3)
    ax4.legend(loc='best', fontsize=9)
    
    plt.tight_layout()
    
    # Lưu figure
    output_path = os.path.join(os.path.dirname(__file__), 'line_extraction_icp_result.png')
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"\n  ✓ Đã lưu kết quả vào: {output_path}")
    
    # Tạo figure thứ 2 cho error history
    fig2, ax = plt.subplots(1, 1, figsize=(10, 6))
    ax.plot(range(1, len(error_history)+1), error_history, 
            'b-o', linewidth=2, markersize=8, markerfacecolor='white', markeredgewidth=2)
    ax.set_xlabel('Iteration', fontsize=12)
    ax.set_ylabel('Average Error (mm)', fontsize=12)
    ax.set_title('ICP Convergence History', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.set_xticks(range(1, len(error_history)+1))
    
    # Annotate first and last error
    ax.annotate(f'{error_history[0]:.2f}mm', 
                xy=(1, error_history[0]), xytext=(1.5, error_history[0]),
                fontsize=10, color='red', fontweight='bold',
                arrowprops=dict(arrowstyle='->', color='red'))
    ax.annotate(f'{error_history[-1]:.2f}mm', 
                xy=(len(error_history), error_history[-1]), 
                xytext=(len(error_history)-0.5, error_history[-1]),
                fontsize=10, color='green', fontweight='bold',
                arrowprops=dict(arrowstyle='->', color='green'))
    
    plt.tight_layout()
    
    # Lưu error history
    error_path = os.path.join(os.path.dirname(__file__), 'icp_error_history.png')
    plt.savefig(error_path, dpi=150, bbox_inches='tight')
    print(f"  ✓ Đã lưu error history vào: {error_path}")
    
    # Close plots instead of showing (for automated testing)
    plt.close('all')
    # Uncomment below to show plots interactively:
    # plt.show()
    
    print("\n" + "=" * 80)
    print("✅ HOÀN THÀNH!")
    print("=" * 80)


if __name__ == "__main__":
    main()
