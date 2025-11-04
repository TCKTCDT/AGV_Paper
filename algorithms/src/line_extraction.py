import numpy as np
import math


class LineExtraction:
    def __init__(self):
        # Storage variables
        self.LASERPOINTS = []       
        self.SEED_SEGMENTS = []
        self.LINE_SEGMENTS = []

        # Threshold
        self.EPSILON = 30   # maximum orthorgonal distance from point to line
        self.DELTA   = 200  # maximum distance from point to point
        self.Kappa   = self.EPSILON * 2
        self.LMIN    = 300  # Minimum length of line segment
        
        # Count variables
        self.NP = len(self.LASERPOINTS) - 1
        self.PMIN = 10      # Minimum points in line segment
        self.SNUM = 6       # Minimum points in seed segment
        self.STEP = min(self.SNUM, self.PMIN - self.SNUM)      # Step size in detect seed segment

    # Functions for math calculation, using @staticmethods
    @staticmethod
    def dis_point2line(point, line_params):
        a, b, c = line_params
        n = np.array([a, b])     # normal vector of line
        return np.abs(np.dot(point, n) + c) / np.linalg.norm(n)
    
    @staticmethod
    def projection_point2line(point, line_params):
        a, b, c = line_params
        n = np.array([a, b])
        return point - n * (np.dot(point, n) + c) / (np.linalg.norm(n) ** 2)
    
    # Function to transform laser points from robot coordinate system to global coordinate system
    @staticmethod
    def AD2pos(distances, angles, robotPosition):
        # trigonometric matrix (cos, sin of angles)
        angle = np.append(np.expand_dims(np.cos(angles), 1), np.expand_dims(np.sin(angles), 1), axis=1)
        return robotPosition + np.expand_dims(distances, 1) * angle
    
    # Function to find intersection of 2 lines
    @staticmethod
    def intersection_2line(robotPosition, laserPoint, line_params):
        """
        Find the intersection points between a line (defined by line_params) 
        and the lines connecting the robot position to each laser point.
        """
        a, b, c = line_params
        n = np.array([a, b])
        v_direc = laserPoint - robotPosition    # Direction vector from robot to laser point
        # Numerator of t
        num = -c - np.dot(robotPosition, n)
        # Denominator of t
        den = np.dot(v_direc, n)
        # Calculate t
        t = num / np.expand_dims(den, len(laserPoint.shape) - 1)
        # Check parallel condition
        if np.all(np.dot(v_direc, n) == 0):
            return np.full(laserPoint.shape, np.inf)
        else:
            return robotPosition + v_direc * t

    # Orthogonal Distance Regression
    @staticmethod
    def odr_fit(data):  # orthogonal distance regression; data is an (n x d) matrix
        """
        Args:
            data: the set of data points to fit, matrix [n x 2]. 
        Returns:
            a, b, c: coefficients of the fitted line
        """
        data_mean = np.mean(data, axis=0)
        _, _, V = np.linalg.svd(data - data_mean)  # singular value decomposition
        return -V[1, 0] * -1e4, V[1, 1] * 1e4, np.dot(data_mean, V[1]) * -1e4   # return coe a, b, c of fitting line
    
    # Function to update line coefficients after adding new point
    @staticmethod
    def update_fit(data, new_point, old_mean, old_cov, n):
        """
        Update the line coefficients incrementally after adding a new point.
        Uses stored mean and covariance to avoid recomputing over all data.
        """
        # Convert inputs to numpy arrays
        new_point = np.array(new_point)
        if new_point.ndim == 1:
            new_point = new_point.reshape(1, -1)
        
        # Update mean: new_mean = old_mean + (new_point - old_mean) / (n+1)
        new_mean = old_mean + (new_point - old_mean) / (n + 1)
        
        # Update covariance:
        # new_cov = (n-1)/n * old_cov + 1/n * (new_point - old_mean)(new_point - new_mean)^T
        if n > 1:  # Ensure n > 1 to avoid division by zero in first update
            new_cov = ((n - 1) / n) * old_cov + (1 / n) * np.outer(new_point - old_mean, new_point - new_mean)
        else:
            new_cov = np.outer(new_point - old_mean, new_point - new_mean)  # Initialize for n=1
        
        # Perform SVD on 2x2 covariance matrix
        _, _, V_new = np.linalg.svd(new_cov)
        
        # Compute line coefficients: a*x + b*y + c = 0
        a = -V_new[1, 0] * -1e4
        b = V_new[1, 1] * 1e4
        c = np.dot(new_mean, V_new[1]) * -1e4
        line_params = (a, b, c)
        # Append new point to data
        data = np.append(data, new_point, axis=0)
        
        return line_params, new_mean, new_cov, data
    
    # Function to save LiDAR data
    def list_lidar_points(self, data):
        self.LASERPOINTS = []
        if not data:
            pass
        else:
            self.LASERPOINTS = np.array(self.AD2pos(data[0], data[1], data[2]), dtype=int)
        self.NP = len(self.LASERPOINTS) - 1
    
    # Function to detect seed segment
    def detect_seed_segment(self, robotPosition, start_index):
        """
        Seed-segment detection

        Args:
            robotPosition : [x, y]
            start_index : starting index to begin searching for seed segment
        """
        self.NP = max(0, self.NP)
        self.SEED_SEGMENTS = []
        
        # Check condition: NP > SNUM (number of points must exceed points in a seed)
        if self.NP < self.SNUM:
            print("Not enough points to detect seed segment")
            return self.SEED_SEGMENTS
        
        # Iterate to find seed, starting from index = i
        for i in range(start_index, self.NP - self.PMIN + 1, self.STEP):
            # Initialize seed flag
            seed_flag = True
            # End index of seed. Seed includes points in range [i, j]
            j = i + self.SNUM
            
            # Check end index
            if j > self.NP:
                break
            
            # Fit a line using seed points
            seed_points = self.LASERPOINTS[i:j]              
            seed_line_params = self.odr_fit(seed_points)     
            
            # Verify if each point in the seed satisfies the seed condition
            for k in range(i, j, 1):
                # Compute intersection points between fitted line and robot-to-point lines
                predicted_points = self.intersection_2line(robotPosition, seed_points, seed_line_params)
                
                # Distance between each seed point and its predicted intersection < delta
                distance_point2point = np.linalg.norm(predicted_points - seed_points, axis=1)
                
                # Orthogonal distance from each seed point to fitted line
                distance_point2line = self.dis_point2line(seed_points, seed_line_params)
                
                # Check both distance conditions
                if np.all(distance_point2line > self.DELTA) and np.all(distance_point2line > self.EPSILON):
                    seed_flag = False
                    break
            
            # If seed satisfies conditions, store it
            if seed_flag:
                seed_segment = {
                    'start_idx': i,    
                    'end_idx': j,      
                    'points': seed_points,
                    'seed_line_params': seed_line_params,
                    'number_of_points': j - i
                }
                self.SEED_SEGMENTS.append(seed_segment)
        return self.SEED_SEGMENTS
    
    # Function to grow seed-segment
    def seed_segment_growing(self, seed_segment):
        # Line parameters to extend, initially equal to seed line parameters
        line_params = seed_segment['seed_line_params']
        
        start_index = seed_segment['start_idx']
        end_index = seed_segment['end_idx']
        points_of_line = seed_segment['points']
        
        # Initialize mean, covariance, and point count for incremental updates
        n = len(points_of_line)
        mean = np.mean(points_of_line, axis=0)
        cov = np.cov(points_of_line, rowvar=False) if n > 1 else np.zeros((2, 2))
        
        # Start extending the line in both directions
        P_begin, P_finish = start_index - 1, end_index + 1
        
        # Extend forward
        while P_finish <= self.NP and self.dis_point2line(self.LASERPOINTS[P_finish], line_params) < self.EPSILON and np.linalg.norm(self.LASERPOINTS[P_finish] - self.LASERPOINTS[P_finish - 1]) < self.Kappa:
            line_params, mean, cov, points_of_line = self.update_fit(points_of_line, self.LASERPOINTS[P_finish], mean, cov, n)
            n += 1
            P_finish += 1
        
        # End forward extension
        P_finish -= 1
        # Refit once to avoid accumulated error
        line_params = self.odr_fit(points_of_line)
        
        # Extend backward
        while P_begin >= 0 and self.dis_point2line(self.LASERPOINTS[P_begin], line_params) < self.EPSILON and np.linalg.norm(self.LASERPOINTS[P_begin] - self.LASERPOINTS[P_begin + 1]) < self.Kappa:
            line_params, mean, cov, points_of_line = self.update_fit(points_of_line, self.LASERPOINTS[P_begin], mean, cov, n)
            n += 1
            P_begin -= 1
        
        # End backward extension
        P_begin += 1
        # Refit once again to avoid accumulated error
        line_params = self.odr_fit(points_of_line)
        
        # FIX: Đếm số điểm chính xác (P_finish - P_begin + 1)
        num_points = P_finish - P_begin + 1
        line_length = np.linalg.norm(self.LASERPOINTS[P_begin] - self.LASERPOINTS[P_finish])
        
        # Check if extended line meets minimum length and point conditions
        if line_length >= self.LMIN and num_points >= self.PMIN:
            line_segment = {
                'start_idx': P_begin,
                'end_idx': P_finish,
                'points': points_of_line,
                'line_params': line_params,
                'number_of_points': num_points
            }
            self.LINE_SEGMENTS.append(line_segment)
            return self.LINE_SEGMENTS
        else:
            return False
    
    def overlap_region_processing(self, number_of_line):
        """
        Process overlapping regions between consecutive line segments
        
        Args:
            number_of_line: number of line segments
        """
        for i in range(number_of_line - 1):
            j = i + 1
            
            # Get start and end indices of line i and line j
            m1, n1 = self.LINE_SEGMENTS[i]['start_idx'], self.LINE_SEGMENTS[i]['end_idx']
            m2, n2 = self.LINE_SEGMENTS[j]['start_idx'], self.LINE_SEGMENTS[j]['end_idx']
            
            # Get line parameters
            line_params_i = self.LINE_SEGMENTS[i]['line_params']
            line_params_j = self.LINE_SEGMENTS[j]['line_params']
            
            # Check overlap condition (m2 <= n1)
            if m2 <= n1:
                # Iterate through overlapping region
                for k in range(m2, n1 + 1):
                    distance_k2line_i = self.dis_point2line(self.LASERPOINTS[k], line_params_i)
                    distance_k2line_j = self.dis_point2line(self.LASERPOINTS[k], line_params_j)
                    
                    # If point k is closer to line i, continue
                    if distance_k2line_i < distance_k2line_j:
                        continue
                    else:
                        # Otherwise, stop
                        break
                
                # Update indices of line i and j
                n1 = k - 1
                m2 = k
                
                # Refit points after split
                if n1 >= m1 and len(self.LASERPOINTS[m1:n1 + 1]) > 0:
                    points_i = self.LASERPOINTS[m1:n1 + 1]
                    self.LINE_SEGMENTS[i]['end_idx'] = n1
                    self.LINE_SEGMENTS[i]['line_params'] = self.odr_fit(points_i)
                    self.LINE_SEGMENTS[i]['number_of_points'] = n1 - m1 + 1
                
                if m2 <= n2 and len(self.LASERPOINTS[m2:n2 + 1]) > 0:
                    points_j = self.LASERPOINTS[m2:n2 + 1]
                    self.LINE_SEGMENTS[j]['start_idx'] = m2
                    self.LINE_SEGMENTS[j]['line_params'] = self.odr_fit(points_j)
                    self.LINE_SEGMENTS[j]['number_of_points'] = n2 - m2 + 1
        
        # Return line segments after overlap processing
        return self.LINE_SEGMENTS
    
    def merge_adjacent_lines(self):
        """
        Merge adjacent line segments that belong to the same line.
        Check if two consecutive segments can be merged based on:
        1. They are adjacent (end of segment i + 1 = start of segment j)
        2. Points from both segments fit well on a single line
        """
        if len(self.LINE_SEGMENTS) < 2:
            return self.LINE_SEGMENTS
        
        merged = []
        i = 0
        
        while i < len(self.LINE_SEGMENTS):
            current_segment = self.LINE_SEGMENTS[i]
            
            # Try to merge with next segments
            j = i + 1
            while j < len(self.LINE_SEGMENTS):
                next_segment = self.LINE_SEGMENTS[j]
                
                # Check if segments are adjacent or close
                gap = next_segment['start_idx'] - current_segment['end_idx']
                if gap > 2:  # Segments too far apart
                    break
                
                # Combine points from both segments
                m1 = current_segment['start_idx']
                n2 = next_segment['end_idx']
                combined_points = self.LASERPOINTS[m1:n2 + 1]
                
                # Fit a line through all combined points
                combined_line_params = self.odr_fit(combined_points)
                
                # Check if all points fit well on the combined line
                distances = np.array([self.dis_point2line(pt, combined_line_params) 
                                     for pt in combined_points])
                if len(distances) > 0:
                    max_distance = np.max(distances)
                else:
                    max_distance = 0  # hoặc np.nan, hoặc return sớm tùy logic của ní

                
                # Check if points are consistent (consecutive points are close)
                point_gaps = []
                for k in range(m1, n2):
                    point_gaps.append(np.linalg.norm(self.LASERPOINTS[k+1] - self.LASERPOINTS[k]))
                max_gap = np.max(point_gaps) if point_gaps else 0
                
                # If all points fit well, merge the segments
                if max_distance < self.EPSILON and max_gap < self.Kappa:
                    # Update current segment to include next segment
                    current_segment = {
                        'start_idx': m1,
                        'end_idx': n2,
                        'points': combined_points,
                        'line_params': combined_line_params,
                        'number_of_points': n2 - m1 + 1
                    }
                    j += 1  # Continue checking next segment
                else:
                    break  # Cannot merge, stop checking
            
            # Add the (possibly merged) segment
            merged.append(current_segment)
            i = j  # Move to next unprocessed segment
        
        # Update LINE_SEGMENTS with merged results
        self.LINE_SEGMENTS = merged
        return self.LINE_SEGMENTS
    
    def filter_short_segments(self):
        """
        Remove line segments that don't meet minimum requirements after processing
        """
        filtered_segments = []
        
        for segment in self.LINE_SEGMENTS:
            m = segment['start_idx']
            n = segment['end_idx']
            num_points = segment['number_of_points']
            
            # Calculate actual line length
            line_length = np.linalg.norm(self.LASERPOINTS[n] - self.LASERPOINTS[m])
            
            # Keep only segments that meet minimum requirements
            if line_length >= self.LMIN and num_points >= self.PMIN:
                filtered_segments.append(segment)
        
        self.LINE_SEGMENTS = filtered_segments
        return self.LINE_SEGMENTS

    def generate(self):
        """
        Generate start and end coordinates of each line segment
        Using projection_point2line to find orthogonal projection points
        """
        line_endpoints = []
        
        for line in self.LINE_SEGMENTS:
            m = line['start_idx']
            n = line['end_idx']
            line_params = line['line_params']
            
            # Get start and end points from LASERPOINTS
            point_m = self.LASERPOINTS[m]
            point_n = self.LASERPOINTS[n]
            
            # Project start point onto the line
            endpoint1 = self.projection_point2line(point_m, line_params)
            endpoint1_x = endpoint1[0]
            endpoint1_y = endpoint1[1]
            
            # Project end point onto the line
            endpoint2 = self.projection_point2line(point_n, line_params)
            endpoint2_x = endpoint2[0]
            endpoint2_y = endpoint2[1]
            
            # Store endpoints in line segment
            line['p1'] = np.array([endpoint1_x, endpoint1_y])
            line['p2'] = np.array([endpoint2_x, endpoint2_y])
            
            # Create output dictionary
            line_output = {
                'x1': endpoint1_x,
                'y1': endpoint1_y,
                'x2': endpoint2_x,
                'y2': endpoint2_y,
                'num_points': line['number_of_points']
            }
            line_endpoints.append(line_output)
        
        return line_endpoints