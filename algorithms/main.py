# import numpy as np
# import matplotlib.pyplot as plt
# import sys
# import os

# # Thêm thư mục gốc (Full_Project) vào sys.path
# sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

# from algorithms.src import LineExtraction
# from algorithms.src import Point2Line_ICP
# from data.data_loader import load_data_file


# def extract_lines_from_scan(scan_points, robot_position=np.array([0, 0])):
#     """
#     Extract line segments from a scan
    
#     Args:
#         scan_points: Nx2 array of points [x, y]
#         robot_position: robot position [x, y]
    
#     Returns:
#         List of line segments
#     """
#     line_extractor = LineExtraction()
    
#     # Convert cartesian points to LASERPOINTS format
#     line_extractor.LASERPOINTS = scan_points
#     line_extractor.NP = len(scan_points) - 1
    
#     print(f"Total points: {len(scan_points)}")
    
#     # Detect seed segments
#     seed_segments = line_extractor.detect_seed_segment(robot_position, start_index=0)
#     print(f"Found {len(seed_segments)} seed segments")
    
#     # Grow seed segments into line segments
#     line_extractor.LINE_SEGMENTS = []
#     for seed in seed_segments:
#         line_extractor.seed_segment_growing(seed)
    
#     print(f"Grown {len(line_extractor.LINE_SEGMENTS)} line segments")
    
#     # Process overlapping regions
#     if len(line_extractor.LINE_SEGMENTS) > 1:
#         line_extractor.overlap_region_processing(len(line_extractor.LINE_SEGMENTS))
#         print(f"After overlap processing: {len(line_extractor.LINE_SEGMENTS)} segments")
    
#     # Merge adjacent lines
#     line_extractor.merge_adjacent_lines()
#     print(f"After merging: {len(line_extractor.LINE_SEGMENTS)} segments")
    
#     # Filter short segments
#     line_extractor.filter_short_segments()
#     print(f"After filtering: {len(line_extractor.LINE_SEGMENTS)} segments")
    
#     # Generate line endpoints
#     line_endpoints = line_extractor.generate()
    
#     return line_extractor.LINE_SEGMENTS, line_endpoints


# def visualize_results(global_points, local_points, global_lines, 
#                      initial_pose, corrected_pose, matched_pairs):
#     """
#     Visualize the ICP matching results
#     """
#     fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 8))
    
#     # === Left plot: Before ICP ===
#     ax1.set_title('Before ICP Matching', fontsize=14, fontweight='bold')
#     ax1.set_xlabel('X (mm)')
#     ax1.set_ylabel('Y (mm)')
#     ax1.axis('equal')
#     ax1.grid(True, alpha=0.3)
    
#     # Plot global scan points
#     ax1.scatter(global_points[:, 0], global_points[:, 1], 
#                c='blue', s=2, alpha=0.3, label='Global scan')
    
#     # Plot global lines
#     for line in global_lines:
#         if 'p1' in line and 'p2' in line:
#             p1, p2 = line['p1'], line['p2']
#             ax1.plot([p1[0], p2[0]], [p1[1], p2[1]], 
#                     'b-', linewidth=2, alpha=0.7)
    
#     # Transform local points with initial pose
#     x, y, theta = initial_pose
#     local_transformed_initial = Point2Line_ICP.transform_points(
#         local_points, x, y, theta)
    
#     ax1.scatter(local_transformed_initial[:, 0], local_transformed_initial[:, 1],
#                c='red', s=2, alpha=0.5, label='Local scan (initial)')
    
#     # Plot robot positions
#     ax1.plot(0, 0, 'bo', markersize=10, label='Global robot')
#     ax1.plot(x, y, 'ro', markersize=10, label='Local robot (initial)')
    
#     # Plot robot orientation
#     ax1.arrow(0, 0, 500*np.cos(0), 500*np.sin(0), 
#              head_width=100, head_length=150, fc='blue', ec='blue', alpha=0.5)
#     ax1.arrow(x, y, 500*np.cos(theta), 500*np.sin(theta),
#              head_width=100, head_length=150, fc='red', ec='red', alpha=0.5)
    
#     ax1.legend(loc='upper right')
    
#     # === Right plot: After ICP ===
#     ax2.set_title('After ICP Matching', fontsize=14, fontweight='bold')
#     ax2.set_xlabel('X (mm)')
#     ax2.set_ylabel('Y (mm)')
#     ax2.axis('equal')
#     ax2.grid(True, alpha=0.3)
    
#     # Plot global scan points
#     ax2.scatter(global_points[:, 0], global_points[:, 1],
#                c='blue', s=2, alpha=0.3, label='Global scan')
    
#     # Plot global lines
#     for line in global_lines:
#         if 'p1' in line and 'p2' in line:
#             p1, p2 = line['p1'], line['p2']
#             ax2.plot([p1[0], p2[0]], [p1[1], p2[1]],
#                     'b-', linewidth=2, alpha=0.7)
    
#     # Transform local points with corrected pose
#     x_corr, y_corr, theta_corr = corrected_pose
#     local_transformed_corrected = Point2Line_ICP.transform_points(
#         local_points, x_corr, y_corr, theta_corr)
    
#     ax2.scatter(local_transformed_corrected[:, 0], local_transformed_corrected[:, 1],
#                c='green', s=2, alpha=0.5, label='Local scan (corrected)')
    
#     # Plot matched pairs
#     if matched_pairs:
#         for local_pt, projection_pt, _, _ in matched_pairs:
#             ax2.plot([local_pt[0], projection_pt[0]], 
#                     [local_pt[1], projection_pt[1]],
#                     'y-', linewidth=0.5, alpha=0.3)
    
#     # Plot robot positions
#     ax2.plot(0, 0, 'bo', markersize=10, label='Global robot')
#     ax2.plot(x_corr, y_corr, 'go', markersize=10, label='Local robot (corrected)')
    
#     # Plot robot orientations
#     ax2.arrow(0, 0, 500*np.cos(0), 500*np.sin(0),
#              head_width=100, head_length=150, fc='blue', ec='blue', alpha=0.5)
#     ax2.arrow(x_corr, y_corr, 500*np.cos(theta_corr), 500*np.sin(theta_corr),
#              head_width=100, head_length=150, fc='green', ec='green', alpha=0.5)
    
#     ax2.legend(loc='upper right')
    
#     plt.tight_layout()
#     plt.show()


# def main():
#     print("=" * 60)
#     print("ICP Point-to-Line Scan Matching Demo")
#     print("=" * 60)
    
#     # === Load scan data ===
#     print("\n[1] Loading scan data...")
#     data_folder = os.path.join(os.path.dirname(__file__), '..', 'data', 'static_data')
#     data_folder = os.path.abspath(data_folder)

    
#     # Load two consecutive scans
#     scan0_path = os.path.join(data_folder, 'scan10.txt')
#     scan1_path = os.path.join(data_folder, 'scan11.txt')
    
#     if not os.path.exists(scan0_path) or not os.path.exists(scan1_path):
#         print(f"Error: Data files not found!")
#         print(f"Please ensure scan0.txt and scan1.txt exist in: {data_folder}")
#         return
    
#     global_scan = load_data_file(scan0_path)  # Reference scan (global map)
#     local_scan = load_data_file(scan1_path)   # Current scan (local map)
    
#     print(f"   - Global scan (scan0): {len(global_scan)} points")
#     print(f"   - Local scan (scan1): {len(local_scan)} points")
    
#     # === Extract lines from global scan ===
#     print("\n[2] Extracting lines from global scan (scan0)...")
#     robot_position_global = np.array([0, 0])
#     global_lines, global_line_endpoints = extract_lines_from_scan(
#         global_scan, robot_position_global)
    
#     if len(global_lines) == 0:
#         print("Error: No lines extracted from global scan!")
#         return
    
#     print(f"\n   Extracted {len(global_lines)} lines from global scan")
#     for i, line in enumerate(global_lines):
#         p1, p2 = line['p1'], line['p2']
#         length = np.linalg.norm(p2 - p1)
#         print(f"   Line {i+1}: {line['number_of_points']} points, "
#               f"length: {length:.1f} mm")
    
#     # === Set initial pose estimate ===
#     print("\n[3] Setting initial pose estimate...")
#     # Assume robot moved slightly between scans
#     # You can adjust these values based on expected motion
#     initial_pose = np.array([0.0, 0.0, np.deg2rad(0)])  # [x, y, theta]
#     print(f"   Initial pose: x={initial_pose[0]:.1f} mm, "
#           f"y={initial_pose[1]:.1f} mm, theta={np.rad2deg(initial_pose[2]):.2f}°")
    
#     # === Perform ICP matching ===
#     print("\n[4] Performing ICP point-to-line matching...")
#     icp = Point2Line_ICP(
#         distance_threshold=200,  # 500 mm
#         max_iteration=50,
#         error_threshold=20       # 20 mm
#     )
    
#     corrected_pose, final_error, num_iterations = icp.match(
#         local_scan, global_lines, initial_pose)
    
#     # === Display results ===
#     print("\n" + "=" * 60)
#     print("ICP MATCHING RESULTS")
#     print("=" * 60)
#     print(f"Number of iterations: {num_iterations}")
#     print(f"Final error: {final_error:.2f} mm")
#     print(f"\nPose correction:")
#     print(f"   Initial pose: x={initial_pose[0]:.1f}, "
#           f"y={initial_pose[1]:.1f}, θ={np.rad2deg(initial_pose[2]):.2f}°")
#     print(f"   Corrected pose: x={corrected_pose[0]:.1f}, "
#           f"y={corrected_pose[1]:.1f}, θ={np.rad2deg(corrected_pose[2]):.2f}°")
#     print(f"   Delta: Δx={corrected_pose[0]-initial_pose[0]:.1f}, "
#           f"Δy={corrected_pose[1]-initial_pose[1]:.1f}, "
#           f"Δθ={np.rad2deg(corrected_pose[2]-initial_pose[2]):.2f}°")
#     print(f"\nMatched pairs: {len(icp.get_matched_pairs())}")
#     print("=" * 60)
    
#     # === Visualize results ===
#     print("\n[5] Visualizing results...")
#     visualize_results(
#         global_scan, local_scan, global_lines,
#         initial_pose, corrected_pose, icp.get_matched_pairs())


# if __name__ == "__main__":
#     main()


import numpy as np
import sys
import os

# Add the project root directory to sys.path
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)  # Full_Project directory
algorithms_dir = os.path.join(project_root, 'algorithms')

# Add both project root and algorithms directory to sys.path
if project_root not in sys.path:
    sys.path.insert(0, project_root)
if algorithms_dir not in sys.path:
    sys.path.insert(0, algorithms_dir)

# Change relative import to absolute import
from algorithms.src.line_extraction import LineExtraction

def run_line_extraction(data):
    data = np.array(data, dtype=float)
    angles = data[:, 0]
    distances = data[:, 1]
    local_robot_position = np.array([0.0, 0.0])

    # Gọi class Line Extraction ra
    line_extractor = LineExtraction()

    # Thêm dữ liệu vào LASERPOINTS
    line_extractor.list_lidar_points([distances, angles, local_robot_position])
    print("Ở đây đã xảy ra lỗi trả về kiểu dữ liệu")
    print("Detect seed segment ...")
    seed_segment = line_extractor.detect_seed_segment(local_robot_position, start_index=0)
    if len(seed_segment) == 0:
        return np.empty((0, 4)), np.empty((0, 4))  # nếu không có gì thì trả mảng rỗng

    # --- IN THÔNG TIN CHI TIẾT CỦA CÁC SEED SEGMENT ---
    print(f"\nFound {len(seed_segment)} seed segment(s). Details:")
    for i, seed in enumerate(seed_segment):
        start_idx = seed.get('start_idx', None)
        end_idx = seed.get('end_idx', None)
        num_pts = seed.get('number_of_points', None)
        seed_params = seed.get('seed_line_params', None)
        points = seed.get('points', None)

        print(f" Seed {i+1}: start_idx={start_idx}, end_idx={end_idx}, num_points={num_pts}")
        if seed_params is not None:
            try:
                a, b, c = seed_params
                print(f"   seed_line_params: a={a:.4e}, b={b:.4e}, c={c:.4e}")
            except Exception:
                print(f"   seed_line_params: {seed_params}")
        if points is not None and len(points) > 0:
            p0 = points[0]
            p_last = points[-1]
            print(f"   first_point: ({p0[0]:.2f}, {p0[1]:.2f}), last_point: ({p_last[0]:.2f}, {p_last[1]:.2f})")
    print("End of seed segment info.\n")
    # --- KẾT THÚC IN THÔNG TIN SEED ---



    # Mở rộng các seed segment
    for idx, seed in enumerate(seed_segment):
        line_segment_growing = line_extractor.seed_segment_growing(seed)
        if line_segment_growing:
            print(f"Seed {idx} mở rộng thành công")
        else:
            print(f"Seed {idx} không tạo thành line segment")

    # Xử lý chồng lấp
    if len(line_extractor.LINE_SEGMENTS) > 1:
        print("\nXử lý vùng chồng lấp...")
        line_extractor.overlap_region_processing(len(line_extractor.LINE_SEGMENTS))
        print("Hoàn thành xử lý vùng chồng lấp")

    # Endpoint của các đoạn line
    print("\nTạo endpoint của line segment...")
    line_endpoints = np.array(line_extractor.generate(), dtype=float)
    print(f"Tạo {len(line_endpoints)} endpoint")

    # Ép toàn bộ LINE_SEGMENTS sang numpy array (nếu có thể)
    try:
        line_segments = np.array(line_extractor.LINE_SEGMENTS, dtype=float)
    except Exception:
        # fallback: convert từng phần tử thủ công (nếu mỗi segment là list các điểm)
        line_segments = [np.array(seg, dtype=float).tolist() for seg in line_extractor.LINE_SEGMENTS]

    # Trả về tuple 2 phần: (LINE_SEGMENTS, ENDPOINTS)
    return line_segments


if __name__ == "__main__":
    result = run_line_extraction(data)








# import numpy as np
# from algorithms.src.line_extraction import LineExtraction
# import os
# import glob

# def run_line_extraction(data):
#     """
#     Hàm chính để chạy line extraction, trả về dữ liệu dạng MATLAB có thể đọc.
    
#     Args:
#         data: numpy array Nx2 chứa [angle (degrees), distance (mm)]
    
#     Returns:
#         dict: Dictionary chứa kết quả có thể đọc bởi MATLAB
#             - 'seed_segments': struct array chứa thông tin các seed segment
#             - 'line_segments': cell array chứa các line segment
#             - 'line_endpoints': Mx4 array chứa [x1, y1, x2, y2] của mỗi line
#     """
#     data = np.array(data, dtype=float)
#     angles = data[:, 0]
#     distances = data[:, 1]
#     local_robot_position = np.array([0.0, 0.0])

#     line_extractor = LineExtraction()
#     line_extractor.list_lidar_points([distances, angles, local_robot_position])

#     print("Detect seed segment ...")
#     seed_segments = line_extractor.detect_seed_segment(local_robot_position, start_index=0)
    
#     if len(seed_segments) == 0:
#         print("No seed segments found.")
#         return {
#             'seed_segments': [],
#             'line_segments': [],
#             'line_endpoints': np.array([])
#         }

#     # --- CHUYỂN ĐỔI SEED SEGMENTS SANG MATLAB STRUCT ---
#     # Tạo list of dict với các field đơn giản
#     matlab_seeds = []
#     for i, seed in enumerate(seed_segments):
#         matlab_seed = {
#             'index': int(i + 1),  # MATLAB indexing starts at 1
#             'start_idx': int(seed.get('start_idx', 0)),
#             'end_idx': int(seed.get('end_idx', 0)),
#             'num_points': int(seed.get('number_of_points', 0)),
#             'line_params': np.array(seed.get('seed_line_params', [0, 0, 0]), dtype=float),
#             'points': np.array(seed.get('points', []), dtype=float)
#         }
#         matlab_seeds.append(matlab_seed)
        
#         # In thông tin chi tiết
#         print(f" Seed {i+1}: start_idx={matlab_seed['start_idx']}, "
#               f"end_idx={matlab_seed['end_idx']}, num_points={matlab_seed['num_points']}")
#         if len(matlab_seed['line_params']) == 3:
#             a, b, c = matlab_seed['line_params']
#             print(f"   line_params: a={a:.4e}, b={b:.4e}, c={c:.4e}")
#         if matlab_seed['points'].size > 0:
#             p0 = matlab_seed['points'][0]
#             p_last = matlab_seed['points'][-1]
#             print(f"   first_point: ({p0[0]:.2f}, {p0[1]:.2f}), "
#                   f"last_point: ({p_last[0]:.2f}, {p_last[1]:.2f})")

#     # --- MỞ RỘNG SEED SEGMENTS ---
#     for idx, seed in enumerate(seed_segments):
#         line_segment_growing = line_extractor.seed_segment_growing(seed)
#         if line_segment_growing:
#             print(f"Seed {idx+1} mo rong thanh cong")
#         else:
#             print(f"Seed {idx+1} khong tao thanh line segment")

#     # --- XỬ LÝ CHỒNG LẤP ---
#     if len(line_extractor.LINE_SEGMENTS) > 1:
#         print("\nXu ly vung chong lap...")
#         line_extractor.overlap_region_processing(len(line_extractor.LINE_SEGMENTS))
#         print("Hoan thanh xu ly vung chong lap")

#     # --- TẠO ENDPOINTS ---
#     print("\nTao endpoint cua line segment...")
#     endpoints_raw = line_extractor.generate()
    
#     # Chuyển đổi endpoints từ list of dict sang numpy array Nx4 [x1, y1, x2, y2]
#     line_endpoints = []
#     if endpoints_raw and len(endpoints_raw) > 0:
#         for endpoint in endpoints_raw:
#             if isinstance(endpoint, dict):
#                 # Nếu endpoint là dict chứa p1, p2
#                 p1 = endpoint.get('p1', [0, 0])
#                 p2 = endpoint.get('p2', [0, 0])
#                 line_endpoints.append([p1[0], p1[1], p2[0], p2[1]])
#             elif isinstance(endpoint, (list, tuple, np.ndarray)) and len(endpoint) >= 4:
#                 # Nếu endpoint đã là array [x1, y1, x2, y2]
#                 line_endpoints.append(endpoint[:4])
#             elif isinstance(endpoint, (list, tuple)) and len(endpoint) == 2:
#                 # Nếu endpoint là tuple (p1, p2)
#                 p1, p2 = endpoint[0], endpoint[1]
#                 line_endpoints.append([p1[0], p1[1], p2[0], p2[1]])
    
#     line_endpoints = np.array(line_endpoints, dtype=float) if line_endpoints else np.empty((0, 4), dtype=float)
#     print(f"Tao {len(line_endpoints)} endpoint")

#     # --- CHUYỂN ĐỔI LINE SEGMENTS SANG MATLAB CELL ARRAY ---
#     # Mỗi line segment là một numpy array Nx2
#     matlab_line_segments = []
#     for seg in line_extractor.LINE_SEGMENTS:
#         # Chuyển đổi segment, xử lý cả dict và array
#         if isinstance(seg, dict):
#             points = seg.get('points', [])
#             matlab_line_segments.append(np.array(points, dtype=float))
#         else:
#             matlab_line_segments.append(np.array(seg, dtype=float))

#     # --- TRẢ VỀ DICT CHO MATLAB ---
#     result = {
#         'seed_segments': matlab_seeds,      # list of dict
#         'line_segments': matlab_line_segments,  # list of numpy arrays
#         'line_endpoints': line_endpoints    # numpy array Mx4
#     }
    
#     return result

# def load_latest_scan_data():
#     """
#     Tải file scan mới nhất từ thư mục data/real_data
#     """
#     # Tìm thư mục data/real_data
#     current_dir = os.path.dirname(os.path.abspath(__file__))
#     project_root = os.path.dirname(current_dir)
#     data_dir = os.path.join(project_root, 'data', 'real_data')
    
#     if not os.path.exists(data_dir):
#         print(f"Khong tim thay thu muc: {data_dir}")
#         return None
    
#     # Tìm file lidar_scan_*.txt mới nhất
#     scan_files = glob.glob(os.path.join(data_dir, 'lidar_scan_*.txt'))
    
#     if not scan_files:
#         print(f"Khong tim thay file scan trong: {data_dir}")
#         return None
    
#     # Sắp xếp theo thời gian sửa đổi, lấy file mới nhất
#     latest_file = max(scan_files, key=os.path.getmtime)
    
#     print(f"Dang xu ly file: {os.path.basename(latest_file)}")
    
#     # Đọc dữ liệu từ file
#     data = []
#     try:
#         with open(latest_file, 'r') as f:
#             lines = f.readlines()
        
#         # Bỏ qua các dòng comment (bắt đầu với %)
#         for line in lines:
#             line = line.strip()
#             if line.startswith('%') or not line:
#                 continue
            
#             parts = line.split()
#             if len(parts) >= 2:
#                 try:
#                     angle = float(parts[0])      # degrees
#                     distance = float(parts[1])   # mm
#                     data.append([angle, distance])
#                 except ValueError:
#                     continue
        
#         if len(data) == 0:
#             print("Khong co du lieu hop le trong file")
#             return None
        
#         print(f"Da tai {len(data)} diem tu file")
#         return np.array(data, dtype=float)
        
#     except Exception as e:
#         print(f"Loi khi doc file: {e}")
#         return None

# def main():
#     """
#     Hàm main để chạy line extraction với file scan mới nhất
#     """
#     print("=" * 60)
#     print("LINE EXTRACTION - LIDAR SCAN PROCESSING")
#     print("=" * 60)
    
#     # Tải dữ liệu scan mới nhất
#     scan_data = load_latest_scan_data()
    
#     if scan_data is None:
#         print("Khong the tai du lieu scan. Thoat chuong trinh.")
#         return
    
#     # Chạy line extraction
#     print(f"\nBat dau line extraction voi {len(scan_data)} diem...")
#     result = run_line_extraction(scan_data)
    
#     # In kết quả tổng kết
#     print("\n" + "=" * 60)
#     print("KET QUA LINE EXTRACTION")
#     print("=" * 60)
#     print(f"So seed segments: {len(result['seed_segments'])}")
#     print(f"So line segments: {len(result['line_segments'])}")
#     print(f"So line endpoints: {len(result['line_endpoints'])}")
    
#     if len(result['line_endpoints']) > 0:
#         print("\nChi tiet cac line segments:")
#         for i, endpoint in enumerate(result['line_endpoints']):
#             x1, y1, x2, y2 = endpoint
#             length = np.sqrt((x2-x1)**2 + (y2-y1)**2)
#             print(f"  Line {i+1}: ({x1:.1f},{y1:.1f}) -> ({x2:.1f},{y2:.1f}), do dai: {length:.1f}mm")
    
#     print("=" * 60)
#     print("Hoan thanh line extraction!")
    
    
    

# # Test function để chạy standalone
# if __name__ == "__main__":
#     main()