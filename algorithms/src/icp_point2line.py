import numpy as np
import math
from .line_extraction import LineExtraction

class Point2Line_ICP():
     def __init__(self, distance_threshold=200, max_iteration=50, error_threshold=20):
          """
          ICP point to line scan matching

          Args:
              distance_threshold (int, optional): maximum distance from point to line for valid pair (mm)
              max_iteration (int, optional): Max iteration of algorithm 
              error_threshold (int, optional): error threshold for convergence (mm)
          """
          
          self.distance_threshold = distance_threshold
          self.max_iteration = max_iteration
          self.error_threshold = error_threshold
          
          self.matched_pairs = []
          self.best_transformation = None
          self.best_error = float('inf')
          
     @staticmethod
     def transform_points(points, delta_x, delta_y, delta_theta):
          """
          Apply transformation to points
          
          Args:
               points: Nx2 array of points
               delta_x: translation of x
               delta_y: translation of y
               delta_theta: rotation (radian)
          
          Return:
               Transformed points
          """
          cos_theta = np.cos(delta_theta)
          sin_theta = np.sin(delta_theta)
          # Rotation matrix
          R = np.array([[cos_theta, -sin_theta],
                        [sin_theta, cos_theta]])  
          # Translation vector
          t = np.array([delta_x, delta_y])
          
          # Apply transformation to points: R * points + t
          transformed = np.dot(points, R.T) + t
          return transformed
     
     
     # Function to calculate distance from a point to a line has params (a, b, c)
     # distance_point2line = LineExtraction.dis_point2line()
     
     @staticmethod
     def projection_point2line(point, line_params):
          """
          Find intersection point between a perpendicular from point to line

          Args:
              point: [x, y] coordinates
              line_params: (a, b, c) line coefficients
          
          Returns:
               Intersection point: [x, y] coordinates
          """
          
          a, b, c = line_params
          # Normal vector of line
          n = np.array([a, b])
          # Intersection point
          intersection = point - n * (np.dot(point, n) + c) / (np.linalg.norm(n) ** 2)
          return intersection
     
     
     def extract_pairs(self, local_points, global_line, current_pose):
          """
          Find pairs between local points and global lines

          Args:
              local_points: Nx2 array of points from local map (current frame)
              global_line: list of line segment (dict) with key "line_params"
              current_pose: current position of robot
              
          Returns:
               list of corresponding pair ([local point, projection point, line_params, normal_vector])
          """
          # Variables to store pairs of corresponding
          pairs = []
          
          # Transform local map to global map using current position
          x, y, theta = current_pose
          # transformed_local_points = self.transform_points(local_points, x, y, theta)
          
          # Find closest line in global map corresponding each point in local map
          for i, local_pt in enumerate(local_points):
               closest_distance = float('inf')
               closest_pair = None
               
               for line in global_line:
                    line_params = line['line_params']
                    
                    # Calculate distance from each point in local map (Local Point - LP) to each line in global map (global line - GL)
                    distance_LP2GL = LineExtraction.dis_point2line(local_pt, line_params)
                    
                    if distance_LP2GL < self.distance_threshold and distance_LP2GL < closest_distance:
                         # Find intersection point (projection point) between LP and GL
                         projection_LP2GL = self.projection_point2line(local_pt, line_params)
                         
                         # Normal vector of corresponding global line - GL
                         a, b, c = line_params
                         normal_vector = np.array([a, b]) / np.sqrt(a**2 + b**2)  # Fixed: np.sprt -> np.sqrt
                         
                         closest_distance = distance_LP2GL
                         # Store: (transformed_local_pt, projection_point, line_params, normal_vector)
                         closest_pair = (local_pt, projection_LP2GL, line_params, normal_vector)
                    
               if closest_pair is not None:
                    pairs.append(closest_pair)
                    
          return pairs
     
     
     def compute_transformation(self, pairs):
          """
          Compute transformation delta_x, delta_y, delta_theta to update 

          Args:
              pairs: List of corresponding pair (LP - GL): (local_pt, projection_pt, line_params, normal_vector)
          Returns:
               (delta_x, delta_y, delta_theta): transformation parameters
          """
          
          # Check pairs list
          n = len(pairs)
          if n == 0:
               return 0, 0, 0
          
          # Build matrices for least squares: AX = B
          # where X = [Δx, Δy, Δθ]^T
          
          sum_matrix = np.zeros((3, 3))
          sum_vector = np.zeros(3)
          
          for local_pt, projection_pt, line_params, normal in pairs:
               # N_j = normal vector
               N_jx, N_jy = normal
               
               # LP_j = local point (already transformed)
               LP_jx, LP_jy = local_pt
               
               # IP_j = intersection/projection point
               IP_jx, IP_jy = projection_pt
               
               # DP = LP - IP (difference vector)
               DP_x = LP_jx - IP_jx
               DP_y = LP_jy - IP_jy
               
               # A = [-LP_jy, LP_jx]^T for rotation component
               A = np.array([-LP_jy, LP_jx])
               AN_j = np.dot(A, normal)
               
               # Build the 3x3 matrix components
               row = np.array([
                    [N_jx**2, N_jx * N_jy, AN_j * N_jx],
                    [N_jx * N_jy, N_jy**2, AN_j * N_jy],
                    [AN_j * N_jx, AN_j * N_jy, AN_j**2]
               ])
               
               sum_matrix += row
               
               # Build the right-hand side vector
               DP_dot_N = DP_x * N_jx + DP_y * N_jy
               DP_dot_A = DP_x * A[0] + DP_y * A[1]
               
               vec = np.array([
                    -DP_dot_N * N_jx,
                    -DP_dot_N * N_jy,
                    -DP_dot_A * AN_j
               ])
               
               sum_vector += vec
          
          # Solve the system: sum_matrix * X = sum_vector
          try:
               transformation = np.linalg.solve(sum_matrix, sum_vector)
               delta_x, delta_y, delta_theta = transformation
               return delta_x, delta_y, delta_theta
          except np.linalg.LinAlgError:
               # Singular matrix, cannot solve
               return 0, 0, 0
      
     def compute_error(self, pairs):
          """
          Compute average error of all pairs
          
          Args:
               pairs: List of (local_point, projection_point, line_params, normal_vector)
               
          Returns:
               Average distance error
          """
          if len(pairs) == 0:
               return float('inf')
          
          total_error = 0
          for local_pt, projection_pt, _, _ in pairs:
               distance = np.linalg.norm(local_pt - projection_pt)
               total_error += distance
          
          avg_error = total_error / len(pairs)
          return avg_error
     
     def match(self, local_points, global_lines, initial_pose):
          """
          Perform ICP point-to-line matching
          
          Args:
               local_points: Nx2 array of points from local map
               global_lines: List of line dictionaries from global map
               initial_pose: [x, y, theta] initial robot pose estimate
               
          Returns:
               corrected_pose: [x, y, theta] corrected robot pose
               final_error: Final matching error
               num_iterations: Number of iterations performed
          """
          current_pose = np.array(initial_pose, dtype=float)
          self.best_error = float('inf')
          self.best_transformation = current_pose.copy()
          
          for iteration in range(self.max_iteration):
               # Extract pairs between local points and global lines
               pairs = self.extract_pairs(local_points, global_lines, current_pose)
               
               if len(pairs) < 3:
                    # Not enough pairs for reliable matching
                    print(f"Iteration {iteration}: Insufficient pairs ({len(pairs)})")
                    break
               
               # Compute transformation
               delta_x, delta_y, delta_theta = self.compute_transformation(pairs)
               
               new_local_points = self.transform_points(local_points, delta_x, delta_y, delta_theta)
               
               
               # Update pose
               current_pose[0] += delta_x
               current_pose[1] += delta_y
               current_pose[2] += delta_theta
               
               # Re-extract pairs with new pose
               new_pairs = self.extract_pairs(new_local_points, global_lines, current_pose)
               
               # Compute error
               error = self.compute_error(new_pairs)
               
               # Store best result
               if error < self.best_error:
                    self.best_error = error
                    self.best_transformation = current_pose.copy()
                    self.matched_pairs = new_pairs
               
               # Check convergence
               if abs(delta_x) < 1 and abs(delta_y) < 1 and abs(delta_theta) < 0.01:
                    print(f"Converged at iteration {iteration} with error {error:.2f} mm")
                    break
               
               if error < self.error_threshold:
                    print(f"Error threshold reached at iteration {iteration} with error {error:.2f} mm")
                    break
          
          # Return best result found
          return self.best_transformation, self.best_error, iteration + 1
     
     def get_matched_pairs(self):
          """
          Get the matched pairs from the last ICP run
          
          Returns:
               List of matched pairs
          """
          return self.matched_pairs