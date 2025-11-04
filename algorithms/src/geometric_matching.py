import numpy as np
from itertools import combinations


class GeometricMatcher:
    """
    Geometric matching algorithm, select 4 points in local map (new frame) and 4 points in global map (older frames) that create similarity shape.
    After that, calculate to make a simple transform.
    """
    
    def __init__(self, distance_threshold= 5.0, angle_threshold=2.0, max_combinations=6000):
        """
        Initialize geometric matcher.
        
        Args:
            distance_threshold: Maximum allowed distance difference between pairs (mm)
            angle_threshold: Maximum allowed angle difference between pairs (degrees)
            max_combinations: Maximum number of combinations to try
        """
        self.distance_threshold = distance_threshold
        self.angle_threshold = np.deg2rad(angle_threshold)
        self.max_combinations = max_combinations
        
    def calculate_distances(self, points):
        """
        Calculate three distances between four points: GD1, GD2, GD3
        GD1: distance(p0, p1)
        GD2: distance(p1, p2)
        GD3: distance(p2, p3)
        
        Args:
            points: numpy array of shape (4, 2)
            
        Returns:
            numpy array of 3 distances [d1, d2, d3]
        """
        d1 = np.linalg.norm(points[1] - points[0])
        d2 = np.linalg.norm(points[2] - points[1])
        d3 = np.linalg.norm(points[3] - points[2])
        return np.array([d1, d2, d3])
    
    def calculate_angles(self, points):
        """
        Calculate two angles between four points: GA1, GA2
        GA1: angle at p1 (formed by p0-p1-p2)
        GA2: angle at p2 (formed by p1-p2-p3)
        
        Args:
            points: numpy array of shape (4, 2)
            
        Returns:
            numpy array of 2 angles [a1, a2] in radians
        """
        # Angle at p1
        v1 = points[0] - points[1]
        v2 = points[2] - points[1]
        cos_a1 = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-10)    # to avoid divide by 0
        cos_a1 = np.clip(cos_a1, -1.0, 1.0)         # limit cosin value to range (-1, 1)
        a1 = np.arccos(cos_a1)
        
        # Angle at p2
        v1 = points[1] - points[2]
        v2 = points[3] - points[2]
        cos_a2 = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-10)     # avoid divide by 0    
        cos_a2 = np.clip(cos_a2, -1.0, 1.0)         # limit cosin value to range (-1, 1)
        a2 = np.arccos(cos_a2)
     
        return np.array([a1, a2])
    
    def check_distances_similar(self, distances_lp, distances_gp):
        """
        Check if distances between LP and GP are similar.
        
        Args:
            distances_lp: 3 distances between 4 points get from local points
            distances_gp: 3 distances between 4 points get from global points
            
        Returns:
            True if all distance differences are below threshold
        """
        diff = np.abs(distances_lp - distances_gp)
        return np.all(diff <= self.distance_threshold)
    
    def check_angles_similar(self, angles_lp, angles_gp):
        """
        Check if angles between LP and GP are similar.
        
        Args:
            angles_lp: 2 angles from local points
            angles_gp: 2 angles from global points
            
        Returns:
            True if all angle differences are below threshold
        """
        diff = np.abs(angles_lp - angles_gp)
        return np.all(diff <= self.angle_threshold)
    
    def is_unique_form_in_map(self, four_points, all_points, distances):
        """
        Check if the form created by four points is unique in the map.
        This prevents matching ambiguity.
        
        Args:
            four_points: The 4 selected points (4, 2)
            all_points: All points in the map (N, 2)
            distances: The 3 distances of the form
            
        Returns:
            True if the form is unique (no other 4 points have similar distances)
        """
        number_of_points = len(all_points)
        if number_of_points < 4:
            return True
        
        # Check a sample of other combinations (not all for efficiency)
        checked = 0
        max_check = min(50, number_of_points)  # Limit checks for efficiency
        
        for _ in range(max_check):
            # Randomly select 4 different points
            indices = np.random.choice(number_of_points, size=4, replace=False)
            test_points = all_points[indices]
            
            # Skip if these are the same points
            if np.allclose(test_points, four_points):
                continue
            
            test_distances = self.calculate_distances(test_points)
            
            # If we find another set with similar distances, not unique
            if np.all(np.abs(test_distances - distances) <= self.distance_threshold):
                return False
            
            checked += 1
        
        return True
    
    def estimate_transformation(self, local_points, global_points):
        """
        Estimate transformation (dx, dy, dtheta) using four point pairs.
        Uses centroid method with SVD for rotation estimation.
        
        Args:
            local_points: 4 points from local map (4, 2)
            global_points: 4 points from global map (4, 2)
            
        Returns:
            tuple: (dx, dy, dtheta) where dx, dy in mm and dtheta in radians
        """
        # Calculate centroids
        local_centroid = np.mean(local_points, axis=0)
        global_centroid = np.mean(global_points, axis=0)
        
        # Center the points
        local_centered = local_points - local_centroid
        global_centered = global_points - global_centroid
        
        # Calculate rotation using cross-covariance matrix
        H = local_centered.T @ global_centered
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        
        # Ensure proper rotation (det(R) = 1)
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1
            R = Vt.T @ U.T
        
        # Extract rotation angle
        dtheta = np.arctan2(R[1, 0], R[0, 0])
        
        # Calculate translation
        t = global_centroid - R @ local_centroid
        dx, dy = t[0], t[1]
        
        return dx, dy, dtheta
    
    def match(self, local_map_points, global_map_points, current_position):
        """
        Perform geometric matching according to the flowchart.
        
        Algorithm flow:
        1. Select 4 LP (Local Points) from Local Map
        2. Select 4 GP (Global Points) from Global Map
        3. Check #1: Is it the only form in the Local Map?
        4. Check #2: Is it the only form in the Global Map?
        5. Calculate distances between LP and GP
        6. Check if distances are similar
        7. Calculate angles between LP and GP
        8. Check if angles are similar
        9. If all checks pass -> Success (End)
        10. If not -> Continue searching
        11. Check #3: Have you searched all the points in the Local Map?
        12. Check #4: Have you searched all the points in the Global Map?
        13. If search exhausted -> Search Failure
        
        Args:
            local_map_points: Points from local map, numpy array shape (N, 2)
            global_map_points: Points from global map, numpy array shape (M, 2)
            current_position: Current estimated position tuple (x, y, theta)
            
        Returns:
            Corrected position (x, y, theta) or None if matching fails
        """
        # Ensure inputs are numpy arrays
        local_map_points = np.array(local_map_points)
        global_map_points = np.array(global_map_points)
        
        n_local = len(local_map_points)
        n_global = len(global_map_points)
        
        # Check minimum requirements
        if n_local < 4 or n_global < 4:
            print("Search Failure: Not enough points (need at least 4 in each map)")
            return None
        
        print(f"Starting geometric matching with {n_local} local points and {n_global} global points")
        
        # Limit combinations for efficiency
        max_local_search = min(n_local, 15)
        max_global_search = min(n_global, 15)
        
        combinations_tried = 0
        
        # Iterate through combinations of 4 points from local map (#3)
        for local_indices in combinations(range(max_local_search), 4):
            # Select LP: 4 points from Local Map
            lp = local_map_points[list(local_indices)]
            
            # Calculate distances between LP
            distances_lp = self.calculate_distances(lp)
            
            # Check #1: Is it the only form in the Local Map?
            if not self.is_unique_form_in_map(lp, local_map_points, distances_lp):
                continue
            
            # Iterate through combinations of 4 points from global map (#4)
            for global_indices in combinations(range(max_global_search), 4):
                combinations_tried += 1
                
                if combinations_tried > self.max_combinations:
                    print(f"Search Failure: Exceeded max combinations ({self.max_combinations})")
                    return None
                
                # Select GP: 4 points from Global Map
                gp = global_map_points[list(global_indices)]
                
                # Calculate distances between GP
                distances_gp = self.calculate_distances(gp)
                
                # Check #2: Is it the only form in the Global Map?
                if not self.is_unique_form_in_map(gp, global_map_points, distances_gp):
                    continue
                
                # Check if distances are similar
                if not self.check_distances_similar(distances_lp, distances_gp):
                    continue
                
                # Distances are similar -> Calculate angles
                angles_lp = self.calculate_angles(lp)
                angles_gp = self.calculate_angles(gp)
                
                # Check if angles are similar
                if not self.check_angles_similar(angles_lp, angles_gp):
                    continue
                
                # All checks passed -> End (Success)
                print(f"Match found after trying {combinations_tried} combinations!")
                print(f"  Distance match: LP={distances_lp}, GP={distances_gp}")
                print(f"  Angle match: LP={np.rad2deg(angles_lp)}°, GP={np.rad2deg(angles_gp)}°")
                
                # Estimate transformation
                dx, dy, dtheta = self.estimate_transformation(lp, gp)
                
                # Apply correction to current position
                x, y, theta = current_position
                corrected_x = x + dx
                corrected_y = y + dy
                corrected_theta = theta + dtheta
                
                # Normalize angle to [-pi, pi]
                corrected_theta = np.arctan2(np.sin(corrected_theta), np.cos(corrected_theta))
                
                print(f"  Position correction: dx={dx:.2f}, dy={dy:.2f}, dtheta={np.rad2deg(dtheta):.2f}°")
                self.matched_local_points = lp
                self.matched_global_points = gp

                return (corrected_x, corrected_y, corrected_theta)
        
        # Searched all combinations -> Search Failure
        print(f"Search Failure: No matching found after trying {combinations_tried} combinations")
        return None
    
    def calculate_matching_error(self, local_points, global_points, dx, dy, dtheta):
        """
        Calculate average matching error after applying transformation.
        
        Args:
            local_points: Local points (4, 2)
            global_points: Global points (4, 2)
            dx, dy, dtheta: Transformation parameters
            
        Returns:
            Average error in mm
        """
        cos_theta = np.cos(dtheta)
        sin_theta = np.sin(dtheta)
        
        # Rotation matrix
        R = np.array([[cos_theta, -sin_theta],
                      [sin_theta, cos_theta]])
        
        # Translation vector
        t = np.array([dx, dy])
        
        # Transform local points
        transformed = (R @ local_points.T).T + t
        
        # Calculate errors
        errors = np.linalg.norm(transformed - global_points, axis=1)
        
        return np.mean(errors)