import numpy as np
import matplotlib.pyplot as plt
import sys
import os


from algorithms.src.icp_point2line import Point2Line_ICP
from algorithms.src.line_extraction import LineExtraction
from data.data_loader import load_data_file


def run_line_extraction(scan_points):
     """
     Function to run line extraction module 
     
     Args:
          scan_points: Nx2 numpy array of 2D points in Cartesian coordinates
     Returns:
          lines: List of extracted lines        
     """
     
     # Initialize line extraction module     
     line_extractor = LineExtraction()
     
     # Robot position in local frame
     robot_pos = np.array([0.0, 0.0])
     
     # Extract distances and angles from scan points
     distances, angles = scan_points[:, 1], scan_points[:, 0]
     
     # Process LiDAR data
     print("Processing LiDAR data...")
     line_extractor.list_lidar_points([distances, angles, robot_pos])
     print(f"Number of LiDAR points stored: {line_extractor.NP + 1}")
     
     # Detect seed segments
     print("Detecting seed segments...")
     seed_segments = line_extractor.detect_seed_segment(robot_pos, start_index = 0)    # list seed segments
     print(f"Tìm thấy {len(seed_segments)} seed segment")
    
     if len(seed_segments) == 0:
        print("Không tìm thấy seed segment nào!")
        return
   
     # Grow seed segments into line segments
     successful_grows = 0
     failed_grows = 0
     print("Growing seed segments into line segments...")
     for idx, seed in enumerate(seed_segments):
          result = line_extractor.seed_segment_growing(seed)
          if result:
               print(f"Seed {idx}: Mở rộng thành công (điểm {seed['start_idx']} → {seed['end_idx']})")
               successful_grows += 1
          else:
               print(f"Seed {idx}: Mở rộng thất bại (điểm {seed['start_idx']} → {seed['end_idx']})")
               failed_grows += 1
     
     print(f"Successful grows: {successful_grows}, Failed grows: {failed_grows}")
     print(f"Number of extracted lines: {len(line_extractor.LINE_SEGMENTS)}")
     
     # Process with overlap region
     print("Processing overlap regions...")
     if len(line_extractor.LINE_SEGMENTS) > 1:
          number_of_lines_before_overlap = len(line_extractor.LINE_SEGMENTS)
          line_extractor.overlap_region_processing(number_of_lines_before_overlap)
          print(f"Number of lines after overlap processing: {len(line_extractor.LINE_SEGMENTS)}")
     
     
     # Combine lines that are close to each other
     print("Combining close lines...")
     if len(line_extractor.LINE_SEGMENTS) > 1:
          number_of_lines_before_merge = len(line_extractor.LINE_SEGMENTS)
          line_extractor.merge_adjacent_lines()
          number_of_lines_after_merge = len(line_extractor.LINE_SEGMENTS)
          print(f"Number of lines after merging: {number_of_lines_after_merge}")
     
     
     # Endpoint generation for each line
     print("Generating endpoints for each line...")
     line_endpoints = line_extractor.generate()
     
     return line_extractor.LINE_SEGMENTS, line_endpoints      



def main():
     print("=" * 60)
     print("Testing Point-to-Line ICP Algorithm")
     print("=" * 60)
     
     
     # Load data
     data_folder = os.path.join(os.path.dirname(__file__), '..', 'data', 'static_data')
     data_folder = os.path.abspath(data_folder)
     
     # Read 2 scans from 2 data files
     scan_src_path = os.path.join(data_folder, 'scan11.txt')
     scan_ref_path = os.path.join(data_folder, 'scan10.txt')
     
     # ICP to transform source to reference
     
     if not os.path.exists(scan_src_path) or not os.path.exists(scan_ref_path):
         print("Data files not found. Please ensure the data files are in the correct directory.")
         return
    
     # Load data from files
     # Output data format: 2 array Nx1 distances and angles
     src_scan = load_data_file(scan_src_path)     # Load reference scan (global frame)
     ref_scan = load_data_file(scan_ref_path)     # Load source scan (local frame)
     
     # ----- Extract lines from scans -----
     print("Step 1: Extracting lines from scans...")
     line_extractor = LineExtraction()
     desination_lines, destination_endpoints = run_line_extraction(ref_scan)

     # Print information of extracted lines
     for idx, line in enumerate(desination_lines):
          print(f"\nLine Segment {idx + 1}:")
          print(f"  Start Index: {line['start_idx']}")
          print(f"  End Index: {line['end_idx']}")
          print(f"  Số điểm: {line['number_of_points']}")
          a, b, c = line['line_params']
          print(f"  Phương trình: {a:.2f}x + {b:.2f}y + {c:.2f} = 0")
          
     
     
if __name__ == "__main__":
     main()
     
     
     
     
     