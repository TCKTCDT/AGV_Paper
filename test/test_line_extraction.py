import numpy as np
import sys
from pathlib import Path
import matplotlib.pyplot as plt

# Add parent directory to path
sys.path.insert(0, str(Path(__file__).parent.parent))

from algorithms.src.line_extraction import LineExtraction


def read_lidar_data(filepath):
    """
    Đọc dữ liệu LIDAR từ file scan{i}.txt
    
    Returns:
        tuple: (distances, angles) - mảng numpy chứa khoảng cách và góc
    """
    angles = []
    distances = []
    
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            # Bỏ qua dòng comment và dòng trống
            if not line or line.startswith('#'):
                continue
            
            parts = line.split()
            if len(parts) >= 2:
                try:
                    angle = float(parts[0])
                    distance = float(parts[1])
                    if distance < 6000:
                        angles.append(np.radians(angle))  # Chuyển từ độ sang radian
                        distances.append(distance)
                except ValueError:
                    continue
    
    return np.array(distances), np.array(angles)


def read_lidar_data_matlab(filepath):
    """
    Đọc dữ liệu LIDAR từ file scan{i}.txt
    
    Returns:
        tuple: (distances, angles) - mảng numpy chứa khoảng cách và góc
    """
    angles = []
    distances = []
    
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            # Bỏ qua dòng comment và dòng trống
            if not line or line.startswith('#'):
                continue
            
            parts = line.split()
            if len(parts) >= 2:
                try:
                    angle = float(parts[0])
                    distance = float(parts[1])
                    if distance < 6000:
                        angles.append(np.radians(angle))  # Chuyển từ độ sang radian
                        distances.append(distance)
                except ValueError:
                    continue
    
    return np.array(distances), np.array(angles)


def plot_results(line_extractor, line_endpoints, distances, angles, robot_position):
    """
    Vẽ so sánh dữ liệu gốc và kết quả line extraction.
    Bên trái: dữ liệu LIDAR gốc
    Bên phải: các line segment đã detect
    """
    fig, axes = plt.subplots(1, 2, figsize=(18, 9))

    # === (1) DỮ LIỆU GỐC ===
    ax1 = axes[0]
    x_raw = distances * np.cos(angles)
    y_raw = distances * np.sin(angles)
    ax1.scatter(x_raw, y_raw, c='blue', s=5, alpha=0.6)
    ax1.scatter(robot_position[0], robot_position[1], c='red', s=120, marker='*', zorder=5)
    ax1.set_title('Raw LIDAR Data', fontsize=14, fontweight='bold')
    ax1.set_xlabel('X (mm)')
    ax1.set_ylabel('Y (mm)')
    ax1.axis('equal')
    ax1.grid(True, alpha=0.3)

    # === (2) KẾT QUẢ LINE EXTRACTION ===
    ax2 = axes[1]
    lidar_points = line_extractor.LASERPOINTS
    ax2.scatter(lidar_points[:, 0], lidar_points[:, 1], c='blue', s=15, alpha=0.5)
    ax2.scatter(robot_position[0], robot_position[1], c='red', s=120, marker='*', zorder=5)

    colors = plt.cm.hsv(np.linspace(0, 1, len(line_endpoints)))

    for endpoint, color in zip(line_endpoints, colors):
        x1, y1 = endpoint['x1'], endpoint['y1']
        x2, y2 = endpoint['x2'], endpoint['y2']
        num_points = endpoint['num_points']
        
        # Vẽ đường thẳng với độ dày tỉ lệ với số điểm
        linewidth = max(2.5, min(5.0, num_points / 10))
        ax2.plot([x1, x2], [y1, y2], color=color, linewidth=linewidth, zorder=2, alpha=1)
        
        # Hiển thị số điểm ở giữa đoạn thẳng
        mid_x, mid_y = (x1 + x2) / 2, (y1 + y2) / 2
        # ax2.text(mid_x, mid_y, f'{num_points}', fontsize=8, 
        #         bbox=dict(boxstyle='round,pad=0.3', facecolor=color, alpha=0.7),
        #         ha='center', va='center')

    ax2.set_title('Detected Line Segments (with point count)', fontsize=14, fontweight='bold')
    ax2.set_xlabel('X (mm)')
    ax2.set_ylabel('Y (mm)')
    ax2.axis('equal')
    ax2.grid(True, alpha=0.3)

    # === SAVE & SHOW ===
    plt.tight_layout()
    output_path = Path(__file__).parent / "line_extraction_comparison.png"
    plt.savefig(output_path, dpi=300, bbox_inches='tight')
    print(f"\nHình ảnh đã được lưu tại: {output_path}")

    plt.show()


def run_line_extraction_test():
    """
    Chạy thuật toán line extraction với dữ liệu từ scan50.txt
    """
    # Đường dẫn file dữ liệu (static data)
    # data_path = Path(__file__).parent.parent / "data" / "static_data" / "scan25.txt"
    
    # real data
    data_path = Path(__file__).parent.parent / "data" / "real_data" / "lidar_scan_1.txt"

    if not data_path.exists():
        print(f"Lỗi: File {data_path} không tồn tại")
        return
    
    print(f"Đang đọc dữ liệu từ: {data_path}")
    
    # Đọc dữ liệu LIDAR
    distances, angles = read_lidar_data_matlab(data_path)
    print(f"Đã đọc {len(distances)} điểm từ file")
    
    # Vị trí robot (gốc tọa độ)
    robot_position = np.array([0.0, 0.0])
    
    # Khởi tạo đối tượng LineExtraction
    line_extractor = LineExtraction()
    
    # Đưa dữ liệu LIDAR vào
    print("Đang xử lý dữ liệu LIDAR...")
    line_extractor.list_lidar_points([distances, angles, robot_position])
    print(f"Số điểm LIDAR được lưu: {line_extractor.NP + 1}")
    
    # Phát hiện seed segment
    print("\n" + "="*60)
    print("BƯỚC 1: PHÁT HIỆN SEED SEGMENT")
    print("="*60)
    seed_segments = line_extractor.detect_seed_segment(robot_position, start_index=0)
    print(f"Tìm thấy {len(seed_segments)} seed segment")
    
    if len(seed_segments) == 0:
        print("Không tìm thấy seed segment nào!")
        return
    
    # Mở rộng seed segment thành line segment
    print("\n" + "="*60)
    print("BƯỚC 2: MỞ RỘNG SEED SEGMENT")
    print("="*60)
    successful_grows = 0
    failed_grows = 0
    
    for idx, seed in enumerate(seed_segments):
        result = line_extractor.seed_segment_growing(seed)
        if result:
            successful_grows += 1
            print(f"✓ Seed {idx}: Mở rộng thành công (điểm {seed['start_idx']} → {seed['end_idx']})")
        else:
            failed_grows += 1
            print(f"✗ Seed {idx}: Không đủ điều kiện")
    
    print(f"\nTổng kết: {successful_grows} thành công, {failed_grows} thất bại")
    print(f"Tổng cộng {len(line_extractor.LINE_SEGMENTS)} line segment được tạo")
    
    # Xử lý các vùng chồng lấp
    if len(line_extractor.LINE_SEGMENTS) > 1:
        print("\n" + "="*60)
        print("BƯỚC 3: XỬ LÝ VÙNG CHỒNG LẤP")
        print("="*60)
        num_before = len(line_extractor.LINE_SEGMENTS)
        line_extractor.overlap_region_processing(len(line_extractor.LINE_SEGMENTS))
        print(f"Hoàn thành xử lý vùng chồng lấp")
        print(f"Số line segment sau xử lý chồng lấp: {len(line_extractor.LINE_SEGMENTS)}")
    
    # *** BỔ SUNG: GOM CÁC ĐOẠN LIỀN NHAU ***
    if len(line_extractor.LINE_SEGMENTS) > 1:
        print("\n" + "="*60)
        print("BƯỚC 4: GOM CÁC ĐOẠN THẲNG LIỀN NHAU")
        print("="*60)
        num_before_merge = len(line_extractor.LINE_SEGMENTS)
        line_extractor.merge_adjacent_lines()
        num_after_merge = len(line_extractor.LINE_SEGMENTS)
        num_merged = num_before_merge - num_after_merge
        print(f"Đã gom {num_merged} cặp đoạn thẳng")
        print(f"Số line segment sau khi gom: {num_after_merge}")
    
    # Lọc các đoạn thẳng quá ngắn
    print("\n" + "="*60)
    print("BƯỚC 5: LỌC CÁC ĐOẠN THẲNG KHÔNG ĐẠT YÊU CẦU")
    print("="*60)
    num_before_filter = len(line_extractor.LINE_SEGMENTS)
    line_extractor.filter_short_segments()
    num_after_filter = len(line_extractor.LINE_SEGMENTS)
    num_filtered = num_before_filter - num_after_filter
    print(f"Đã loại bỏ {num_filtered} đoạn thẳng không đạt yêu cầu")
    print(f"Số line segment cuối cùng: {num_after_filter}")
    
    # Tạo endpoint của các line segment
    print("\n" + "="*60)
    print("BƯỚC 6: TẠO ENDPOINT CỦA LINE SEGMENT")
    print("="*60)
    line_endpoints = line_extractor.generate()
    print(f"Tạo {len(line_endpoints)} endpoint")
    
    # In kết quả
    print("\n" + "="*60)
    print("KẾT QUẢ CUỐI CÙNG - LINE EXTRACTION")
    print("="*60)
    
    total_length = 0
    for idx, endpoint in enumerate(line_endpoints):
        # Tính độ dài đoạn thẳng
        length = np.sqrt((endpoint['x2'] - endpoint['x1'])**2 + 
                        (endpoint['y2'] - endpoint['y1'])**2)
        total_length += length
        
        print(f"\nLine {idx + 1}:")
        print(f"  Point 1: ({endpoint['x1']:.2f}, {endpoint['y1']:.2f})")
        print(f"  Point 2: ({endpoint['x2']:.2f}, {endpoint['y2']:.2f})")
        print(f"  Độ dài: {length:.2f} mm")
        print(f"  Số điểm: {endpoint['num_points']}")
    
    print(f"\n→ Tổng độ dài các đoạn thẳng: {total_length:.2f} mm")
    
    # In thông tin chi tiết về line segment
    print("\n" + "="*60)
    print("THÔNG TIN CHI TIẾT VỀ CÁC LINE SEGMENT")
    print("="*60)
    
    for idx, line in enumerate(line_extractor.LINE_SEGMENTS):
        print(f"\nLine Segment {idx + 1}:")
        print(f"  Start Index: {line['start_idx']}")
        print(f"  End Index: {line['end_idx']}")
        print(f"  Số điểm: {line['number_of_points']}")
        a, b, c = line['line_params']
        print(f"  Phương trình: {a:.2f}x + {b:.2f}y + {c:.2f} = 0")
    
    # Vẽ kết quả
    print("\n" + "="*60)
    print("VẼ KẾT QUẢ")
    print("="*60)
    plot_results(line_extractor, line_endpoints, distances, angles, robot_position)
    
    return line_extractor, line_endpoints


if __name__ == "__main__":
    try:
        line_extractor, endpoints = run_line_extraction_test()
        print("\n" + "="*60)
        print("HOÀN THÀNH THÀNH CÔNG!")
        print("="*60)
    except Exception as e:
        print(f"\n{'='*60}")
        print("LỖI XẢY RA!")
        print("="*60)
        print(f"Chi tiết lỗi: {e}")
        import traceback
        traceback.print_exc()