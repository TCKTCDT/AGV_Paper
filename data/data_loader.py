import os
import numpy as np


def load_data_file(file_path):
     """
     Args:
         file_path: đường dẫn tới file data
     Output:
          np.ndarray: mảng 2 cột [angle, distance] 
     """
     
     angles = []
     distances = []
     qualities = []
     data = []
     with open(file_path, 'r') as f:
          lines = f.readlines()
          
     # skip header line
     for line in lines: 
          if line.startswith('#') or not line.strip():
               continue
          parts = line.split()
          if len(parts) > 2:
               # Read angle and distance values
               angle = np.deg2rad(float(parts[0]))   # convert to radians
               distance = float(parts[1])
               quality = float(parts[2])
               if distance < 5000 and quality >= 15:
                    angles.append(angle)
                    distances.append(distance)
                    qualities.append(quality)

     data = np.column_stack((angles, distances, qualities))
     if data.size > 0:
          sorted_indices = np.argsort(data[:, 0])
          data = data[sorted_indices]
     
     return data



def load_data_file_matlab(file_path):
     """
     Args:
         file_path: đường dẫn tới file data
     Output:
          np.ndarray: mảng 2 cột [angle, distance] 
     """
     
     data = []
     with open(file_path, 'r') as f:
          lines = f.readlines()
          
     # Đối với định dạng file hiện tại, bỏ qua dòng header
     for line in lines: 
          if line.startswith('#') or not line.strip():
               continue
          parts = line.split()
          if len(parts) >= 2:
               # đọc giá trị góc và khoảng cách
               angle = np.deg2rad(float(parts[0]))
               distance = float(parts[1])
               if distance < 6000:
                    # chuyển sang tọa độ Cartesian
                    x = distance * np.cos(angle)
                    y = distance * np.sin(angle)
                    data.append([x, y])
     return np.array(data)   


     

def load_all_scan(folder_path):
     all_data = []
     for file in sorted(os.listdir(folder_path)):
          if file.startswith("scan") and file.endswitch(".txt"):
               file_path = os.path.join(folder_path, file)
               scan_data = load_data_file(file_path)
               all_data.append(scan_data)
     return all_data

       