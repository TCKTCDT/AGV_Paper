import numpy as np
from typing import Tuple, List, Optional
import matplotlib.pyplot as plt


class ICPPointToLine:
    """
    ICP Point-to-Line algorithm based on Cho et al. (2018)
    "Indoor SLAM application using geometric and ICP matching methods based on line features"
    
    This implements the least square method of point-to-line matching described in Section 3.3.2
    """
    
    def __init__(self, max_iterations: int = 20, distance_threshold: float = 0.5, 
                 convergence_threshold: float = 1e-4):
        """
        Initialize ICP Point-to-Line matcher
        
        Args:
            max_iterations: Maximum number of ICP iterations
            distance_threshold: Threshold for point-to-line pairing (Th1 in paper)
            convergence_threshold: Convergence criterion for position change
        """
        self.max_iterations = max_iterations
        self.distance_threshold = distance_threshold
        self.convergence_threshold = convergence_threshold
    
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
    
    def extract_pairs(self, local_points: np.ndarray, global_lines: List[Tuple[np.ndarray, np.ndarray]]) -> List[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """
        Extract point-to-line pairs based on distance threshold
        
        Args:
            local_points: Nx2 array of local map points
            global_lines: List of line segments [(start, end), ...]
            
        Returns:
            List of tuples (local_point, intersection_point, normal_vector)
        """
        pairs = []
        
        for lp in local_points:
            min_distance = float('inf')
            best_intersection = None
            best_normal = None
            
            for line_start, line_end in global_lines:
                distance, intersection = self.point_to_line_distance(lp, line_start, line_end)
                
                if distance < min_distance and distance < self.distance_threshold:
                    min_distance = distance
                    best_intersection = intersection
                    
                    # Calculate normal vector (Equation 4 in paper)
                    line_vec = line_end - line_start
                    line_length = np.linalg.norm(line_vec)
                    
                    if line_length > 1e-6:
                        # Normal vector perpendicular to line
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
            
            # A matrix component: [-lp_x, lp_y]^T * normal
            A = np.array([-lp[0], lp[1]])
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
    
    def transform_points(self, points: np.ndarray, delta: np.ndarray) -> np.ndarray:
        """
        Transform points by [dx, dy, dtheta]
        
        Args:
            points: Nx2 array of points
            delta: [dx, dy, dtheta] transformation
            
        Returns:
            Transformed points
        """
        dx, dy, dtheta = delta
        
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
        
        # Apply transformation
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
    
    def align(self, local_points: np.ndarray, global_lines: List[Tuple[np.ndarray, np.ndarray]], 
              initial_pose: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, List[float]]:
        """
        Perform ICP point-to-line alignment
        
        Args:
            local_points: Nx2 array of local map points
            global_lines: List of line segments in global map [(start, end), ...]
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
        
        for iteration in range(self.max_iterations):
            # Extract pairs
            pairs = self.extract_pairs(current_points, global_lines)
            
            if len(pairs) < 3:
                print(f"Warning: Only {len(pairs)} pairs found at iteration {iteration}")
                break
            
            # Compute transformation increment
            delta = self.compute_transform(pairs)
            
            # Update points
            current_points = self.transform_points(current_points, delta)
            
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
            
            # Check convergence
            delta_norm = np.linalg.norm(delta)
            if delta_norm < self.convergence_threshold:
                print(f"Converged at iteration {iteration+1}")
                break
        
        return best_pose, current_points, error_history


def visualize_alignment(local_points: np.ndarray, global_lines: List[Tuple[np.ndarray, np.ndarray]], 
                       aligned_points: np.ndarray, error_history: List[float]):
    """Visualize the ICP alignment results"""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
    
    # Plot alignment
    ax1.scatter(local_points[:, 0], local_points[:, 1], c='blue', s=30, alpha=0.5, label='Local Points (Original)')
    ax1.scatter(aligned_points[:, 0], aligned_points[:, 1], c='red', s=30, alpha=0.5, label='Local Points (Aligned)')
    
    # Plot global lines
    for line_start, line_end in global_lines:
        ax1.plot([line_start[0], line_end[0]], [line_start[1], line_end[1]], 'g-', linewidth=2, alpha=0.7)
    
    ax1.set_xlabel('X')
    ax1.set_ylabel('Y')
    ax1.set_title('ICP Point-to-Line Alignment')
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    ax1.axis('equal')
    
    # Plot error history
    ax2.plot(error_history, 'b-o', linewidth=2, markersize=6)
    ax2.set_xlabel('Iteration')
    ax2.set_ylabel('Average Error')
    ax2.set_title('Convergence History')
    ax2.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()


# Example usage
if __name__ == "__main__":
    # Create sample global map lines (rectangular environment)
    global_lines = [
        (np.array([0.0, 0.0]), np.array([10.0, 0.0])),    # Bottom
        (np.array([10.0, 0.0]), np.array([10.0, 8.0])),   # Right
        (np.array([10.0, 8.0]), np.array([0.0, 8.0])),    # Top
        (np.array([0.0, 8.0]), np.array([0.0, 0.0])),     # Left
        (np.array([3.0, 3.0]), np.array([7.0, 3.0])),     # Internal line
    ]
    
    # Create local points with transformation and noise
    true_pose = np.array([1.5, 2.0, np.pi/6])  # [x, y, theta]
    
    # Sample points along lines
    n_points = 50
    local_points_base = []
    for line_start, line_end in global_lines[:4]:  # Use first 4 lines
        t = np.linspace(0, 1, n_points // 4)
        points = line_start[np.newaxis, :] + t[:, np.newaxis] * (line_end - line_start)[np.newaxis, :]
        local_points_base.append(points)
    
    local_points_base = np.vstack(local_points_base)
    
    # Apply inverse transformation (to create misaligned local points)
    theta = true_pose[2]
    R_inv = np.array([
        [np.cos(-theta), -np.sin(-theta)],
        [np.sin(-theta), np.cos(-theta)]
    ])
    local_points = (R_inv @ (local_points_base - true_pose[:2]).T).T
    
    # Add noise
    local_points += np.random.normal(0, 0.05, local_points.shape)
    
    # Run ICP
    icp = ICPPointToLine(max_iterations=20, distance_threshold=0.5)
    
    # Start with perturbed initial pose
    initial_pose = true_pose + np.array([0.3, -0.2, 0.1])
    
    print(f"True pose: {true_pose}")
    print(f"Initial pose: {initial_pose}")
    
    final_pose, aligned_points, error_history = icp.align(local_points, global_lines, initial_pose)
    
    print(f"Final pose: {final_pose}")
    print(f"Pose error: {np.abs(final_pose - true_pose)}")
    print(f"Final average error: {error_history[-1]:.6f}")
    
    # Visualize
    visualize_alignment(local_points, global_lines, aligned_points, error_history)