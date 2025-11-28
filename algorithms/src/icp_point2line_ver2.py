import numpy as np
from typing import Tuple, List, Optional


class Point2Line_ICP():
    """
    ICP Point-to-Line algorithm based on Cho et al. (2018)
    "Indoor SLAM application using geometric and ICP matching methods based on line features"
    
    This implements the least square method of point-to-line matching described in Section 3.3.2
    """
    
    def __init__(self, max_iterations: int = 20, distance_threshold: float = 200.0, 
                 convergence_threshold: float = 1e-4):
        """
        Initialize ICP Point-to-Line matcher
        
        Args:
            max_iterations: Maximum number of ICP iterations
            distance_threshold: Threshold for point-to-line pairing (Th1 in paper, in mm)
            convergence_threshold: Convergence criterion for position change
        """
        self.max_iterations = max_iterations
        self.distance_threshold = distance_threshold
        self.convergence_threshold = convergence_threshold
        
        # Store matched pairs and best results
        self.matched_pairs = []
        self.best_transformation = None
        self.best_error = float('inf')
    
    def point_to_line_distance(self, point: np.ndarray, line_start: np.ndarray, 
                               line_end: np.ndarray) -> Tuple[float, np.ndarray]:
        """
        Calculate perpendicular distance from point to line and intersection point
        
        Args:
            point: 2D point [x, y]
            line_start: Line start point [x, y]
            line_end: Line end point [x, y]
            
        Returns:
            distance: Perpendicular distance to line
            intersection: Intersection point on the line
        """
        # Line vector
        line_vec = line_end - line_start
        line_length = np.linalg.norm(line_vec)
        
        if line_length < 1e-6:
            return np.linalg.norm(point - line_start), line_start
        
        # Normalized line direction
        line_dir = line_vec / line_length
        
        # Vector from line start to point
        point_vec = point - line_start
        
        # Project point onto line
        projection_length = np.dot(point_vec, line_dir)
        projection_length = np.clip(projection_length, 0, line_length)
        
        # Intersection point
        intersection = line_start + projection_length * line_dir
        
        # Distance
        distance = np.linalg.norm(point - intersection)
        
        return distance, intersection
    
    def extract_pairs(self, local_points: np.ndarray, 
                     global_lines: List[dict]) -> List[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """
        Extract point-to-line pairs based on distance threshold
        
        Args:
            local_points: Nx2 array of local map points (already transformed)
            global_lines: List of line segment dictionaries with 'p1' and 'p2' keys
            
        Returns:
            List of tuples (local_point, intersection_point, normal_vector)
        """
        pairs = []
        
        for lp in local_points:
            min_distance = float('inf')
            best_intersection = None
            best_normal = None
            
            for line in global_lines:
                # Extract line endpoints
                if 'p1' in line and 'p2' in line:
                    line_start = np.array(line['p1'])
                    line_end = np.array(line['p2'])
                else:
                    continue
                
                distance, intersection = self.point_to_line_distance(lp, line_start, line_end)
                
                if distance < min_distance and distance < self.distance_threshold:
                    min_distance = distance
                    best_intersection = intersection
                    
                    # Calculate normal vector (Equation 4 in paper)
                    line_vec = line_end - line_start
                    line_length = np.linalg.norm(line_vec)
                    
                    if line_length > 1e-6:
                        # Normal vector perpendicular to line (normalized)
                        best_normal = np.array([
                            -(line_end[1] - line_start[1]) / line_length,
                            (line_end[0] - line_start[0]) / line_length
                        ])
            
            if best_intersection is not None:
                pairs.append((lp, best_intersection, best_normal))
        
        return pairs
    
    def compute_transform(self, pairs: List[Tuple[np.ndarray, np.ndarray, np.ndarray]]) -> np.ndarray:
        """
        Compute transformation [dx, dy, dtheta] using least squares (Equation 7 in paper)
        
        Args:
            pairs: List of (local_point, intersection_point, normal_vector)
            
        Returns:
            delta: [dx, dy, dtheta] transformation increment
        """
        if len(pairs) == 0:
            return np.zeros(3)
        
        n = len(pairs)
        
        # Build matrices for Equation 7
        H = np.zeros((3, 3))
        b = np.zeros(3)
        
        for lp, ip, normal in pairs:
            # Normal vector components
            nx, ny = normal[0], normal[1]
            
            # A matrix component: [-lp_y, lp_x]^T for rotation
            A = np.array([-lp[1], lp[0]])
            A_dot_N = np.dot(A, normal)
            
            # Difference vector
            DP = lp - ip
            DP_dot_N = np.dot(DP, normal)
            
            # Build H matrix (sum of outer products)
            H[0, 0] += nx * nx
            H[0, 1] += nx * ny
            H[0, 2] += A_dot_N * nx
            
            H[1, 0] += ny * nx
            H[1, 1] += ny * ny
            H[1, 2] += A_dot_N * ny
            
            H[2, 0] += A_dot_N * nx
            H[2, 1] += A_dot_N * ny
            H[2, 2] += A_dot_N * A_dot_N
            
            # Build b vector
            b[0] += -DP_dot_N * nx
            b[1] += -DP_dot_N * ny
            b[2] += -DP_dot_N * A_dot_N
        
        # Solve H * delta = b
        try:
            delta = np.linalg.solve(H, b)
        except np.linalg.LinAlgError:
            # If singular, use pseudo-inverse
            delta = np.linalg.lstsq(H, b, rcond=None)[0]
        
        return delta
    
    @staticmethod
    def transform_points(points: np.ndarray, dx: float, dy: float, dtheta: float) -> np.ndarray:
        """
        Transform points by [dx, dy, dtheta]
        
        Args:
            points: Nx2 array of points
            dx: Translation in x
            dy: Translation in y
            dtheta: Rotation angle (radians)
            
        Returns:
            Transformed points
        """
        # Rotation matrix (small angle approximation from Equation 5)
        if abs(dtheta) < 0.1:  # Small angle
            R = np.array([
                [1, -dtheta],
                [dtheta, 1]
            ])
        else:  # Large angle, use exact rotation
            R = np.array([
                [np.cos(dtheta), -np.sin(dtheta)],
                [np.sin(dtheta), np.cos(dtheta)]
            ])
        
        # Apply transformation: R * points^T + translation
        transformed = (R @ points.T).T + np.array([dx, dy])
        
        return transformed
    
    def compute_error(self, pairs: List[Tuple[np.ndarray, np.ndarray, np.ndarray]]) -> float:
        """
        Compute average point-to-line error
        
        Args:
            pairs: List of (local_point, intersection_point, normal_vector)
            
        Returns:
            Average error
        """
        if len(pairs) == 0:
            return float('inf')
        
        total_error = 0.0
        for lp, ip, normal in pairs:
            diff = lp - ip
            error = abs(np.dot(diff, normal))
            total_error += error
        
        return total_error / len(pairs)
    
    def align(self, local_points: np.ndarray, global_lines: List[dict], 
              initial_pose: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, List[float]]:
        """
        Perform ICP point-to-line alignment
        
        Args:
            local_points: Nx2 array of local map points
            global_lines: List of line segment dictionaries in global map with 'p1' and 'p2' keys
            initial_pose: Initial pose [x, y, theta]. If None, uses identity
            
        Returns:
            final_pose: Final pose [x, y, theta]
            aligned_points: Transformed local points
            error_history: List of errors at each iteration
        """
        if initial_pose is None:
            current_pose = np.zeros(3)
        else:
            current_pose = initial_pose.copy()
        
        # Transform local points to current pose
        current_points = local_points.copy()
        if np.any(current_pose != 0):
            theta = current_pose[2]
            R = np.array([
                [np.cos(theta), -np.sin(theta)],
                [np.sin(theta), np.cos(theta)]
            ])
            current_points = (R @ current_points.T).T + current_pose[:2]
        
        error_history = []
        best_pose = current_pose.copy()
        best_error = float('inf')
        best_points = current_points.copy()
        
        for iteration in range(self.max_iterations):
            # Extract pairs
            pairs = self.extract_pairs(current_points, global_lines)
            
            if len(pairs) < 3:
                print(f"Warning: Only {len(pairs)} pairs found at iteration {iteration}")
                break
            
            # Compute transformation increment
            delta = self.compute_transform(pairs)
            
            # Update points
            current_points = self.transform_points(current_points, delta[0], delta[1], delta[2])
            
            # Update pose
            current_pose[:2] += delta[:2]
            current_pose[2] += delta[2]
            
            # Compute error
            error = self.compute_error(pairs)
            error_history.append(error)
            
            # Track best solution
            if error < best_error:
                best_error = error
                best_pose = current_pose.copy()
                best_points = current_points.copy()
                self.matched_pairs = pairs
            
            # Check convergence
            delta_norm = np.linalg.norm(delta)
            if delta_norm < self.convergence_threshold:
                print(f"Converged at iteration {iteration+1} with error {error:.2f}")
                break
        
        # Store best results
        self.best_transformation = best_pose
        self.best_error = best_error
        
        return best_pose, best_points, error_history
    
    def match(self, local_points: np.ndarray, global_lines: List[dict], 
              initial_pose: np.ndarray) -> Tuple[np.ndarray, float, int]:
        """
        Perform ICP point-to-line matching (compatibility wrapper)
        
        Args:
            local_points: Nx2 array of points from local map
            global_lines: List of line dictionaries from global map
            initial_pose: [x, y, theta] initial robot pose estimate
            
        Returns:
            corrected_pose: [x, y, theta] corrected robot pose
            final_error: Final matching error
            num_iterations: Number of iterations performed
        """
        final_pose, aligned_points, error_history = self.align(local_points, global_lines, initial_pose)
        num_iterations = len(error_history)
        final_error = error_history[-1] if error_history else float('inf')
        
        return final_pose, final_error, num_iterations
    
    def get_matched_pairs(self) -> List[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """
        Get the matched pairs from the last ICP run
        
        Returns:
            List of matched pairs (local_point, intersection_point, normal_vector)
        """
        return self.matched_pairs
