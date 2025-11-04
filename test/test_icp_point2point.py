import numpy as np
import networkx as nx
from sklearn.neighbors import NearestNeighbors
import matplotlib.pyplot as plt
import scipy.sparse as ss
import scipy.sparse.linalg as ssl
import math

# Hàm đọc dữ liệu từ file text
def read_scan_file(filename):
    angles = []
    ranges = []
    
    with open(filename, 'r') as file:
        lines = file.readlines()
        
        for line in lines:
            if line.startswith("#"):
                continue
            
            data = line.split()
            angle = float(data[0])
            distance = float(data[1])
            
            
            if (distance <= 10000):
                angles.append(angle)
                ranges.append(distance)
    
    return np.array(angles), np.array(ranges)

# Danh sách các file scan
file_names = [f"data/scan{i}.txt" for i in range(0, 70)]

# Khởi tạo ma trận scans
scans = []

for file_name in file_names:
    angles, ranges = read_scan_file(file_name)
    
    
    # Chuyển đổi sang tọa độ Cartesian
    x = ranges/10 * np.cos((-angles) * np.pi / 180)  # Đổi góc từ độ sang radian
    y = ranges/10 * np.sin((-angles) * np.pi / 180)
    cartesian = np.vstack((x, y)).T  # M x 2
    
    # Thêm điểm (0,0) vào mỗi lần quét
    cartesian = np.vstack(([0, 0], cartesian))
    
    # Tạo dictionary cho mỗi lần quét
    scan = {
        'ranges': ranges,
        'angles': angles,
        'cartesian': cartesian
    }
    
    # Thêm vào ma trận scans
    scans.append(scan)

# Triển khai ICP
# best_fit_transform function
def best_fit_transform(A, B):
    m = A.shape[1]
    centroid_A = np.mean(A, axis=0)
    centroid_B = np.mean(B, axis=0)
    AA = A - centroid_A 
    BB = B - centroid_B
    H = np.dot(AA.T, BB)
    U, S, Vt = np.linalg.svd(H)
    R = np.dot(Vt.T, U.T)
    if np.linalg.det(R) < 0:
        Vt[m-1, :] *= -1
        R = np.dot(Vt.T, U.T)
    t = centroid_B.T - np.dot(R, centroid_A.T)
    T = np.identity(m + 1)
    T[:m, :m] = R
    T[:m, m] = t
    return T, R, t

# nearest_neighbor function
def nearest_neighbor(src, dst):
    neigh = NearestNeighbors(n_neighbors=1)
    neigh.fit(dst)
    distances, indices = neigh.kneighbors(src, return_distance=True)
    return distances.ravel(), indices.ravel()

# ICP function with improvements
def icp(A, B, init_pose=None, max_iterations=50, tolerance=0.001, inlier_ratio=0.85):
    maxDim = min(A.shape[0], B.shape[0])
    A = A[0:maxDim]
    B = B[0:maxDim]
    m = A.shape[1]
    src = np.ones((m+1,A.shape[0]))
    dst = np.ones((m+1,B.shape[0]))
    src[:m,:] = np.copy(A.T)
    dst[:m,:] = np.copy(B.T)
    if init_pose is not None:
        src = np.dot(init_pose, src)
    prev_error = 0
    for i in range(max_iterations):
        distances, indices = nearest_neighbor(src[:m, :].T, dst[:m, :].T)
        sorted_indices = np.argsort(distances)
        inlier_count = int(len(distances) * inlier_ratio)
        inlier_indices = sorted_indices[:inlier_count]
        T, _, _ = best_fit_transform(src[:m, inlier_indices].T, dst[:m, indices[inlier_indices]].T)
        src = np.dot(T, src)
        mean_error = np.mean(distances[inlier_indices])
        if np.abs(prev_error - mean_error) < tolerance:
            break
        prev_error = mean_error
    T, _, _ = best_fit_transform(A, src[:m, :].T)
    return T



def mat2vec(mat):
    vec = np.mat(np.zeros((3, 1)))
    vec[0, 0] = mat[0, 2]
    vec[1, 0] = mat[1, 2]
    vec[2, 0] = np.arctan2(mat[1, 0], mat[0, 0])
    return vec

def vec2mat(vec):
    if vec.shape != (3, 1):
        return 0
    
    c = math.cos(vec[2, 0])
    s = math.sin(vec[2, 0])
    
    mat = np.mat([
        [c, -s, vec[0,0]], # [cos(yaw) -sin(yaw) x]
        [s,  c, vec[1,0]], # [sin(yaw)  cos(yaw) y]
        [0,  0,        1]  # [   0         0     1]
    ])
    
    return mat

def id2idx(Id):
    idx = [3 * Id, 3 * (Id + 1)]
    return idx


# Map procedure
S0 = np.array(scans[0]['cartesian'])
TG = np.identity(3)
M = []
M0 = np.dot(TG[:2, :2], S0.T).T + TG[:2, 2]
M.append(M0)
for i in range(1, len(scans)):
    curr_scan = np.array(scans[i]['cartesian'])
    prev_scan = np.array(scans[i - 1]['cartesian'])
    T = icp(curr_scan, prev_scan)
    TG = np.dot(TG, T)
    Mi = np.dot(TG[:2, :2], curr_scan.T).T + TG[:2, 2]
    M.append(Mi)
    
# M contains the transformed scans in the global coordinate system   
    
    
# Khởi tạo đồ thị với nodes đầu tiên
graph = nx.Graph()

# Thêm node đầu tiên vào đồ thị
initial_pose = np.identity(3)
graph.add_node(0, pose = initial_pose)

# Hàm thêm node vào đồ thị
def add_node(graph, node_id, pose):
    graph.add_node(node_id, pose=pose)

# Hàm thêm edge vào đồ thị
def add_edge(graph, from_node, to_node, transform):
    graph.add_edge(from_node, to_node, transform=transform)

# Lặp qua các lần quét và thêm nodes và edges vào đồ thị
for i in range(1, len(scans)):
    prev_scan = scans[i - 1]['cartesian']
    curr_scan = scans[i]['cartesian']
    
    # Thực hiện ICP để tìm phép biến đổi giữa lần quét trước và lần quét hiện tại
    T = icp(curr_scan, prev_scan)
    
    # Tính toán pose hiện tại dựa trên pose trước đó và phép biến đổi T
    prev_pose = graph.nodes[i - 1]['pose']
    curr_pose = np.dot(prev_pose, T)
    
    # Thêm node mới và edge vào đồ thị
    add_node(graph, i, curr_pose)
    add_edge(graph, i - 1, i, T)

    # Tính toán và in hàm lỗi eij
    prev_position = graph.nodes[i - 1]['pose'][:2, 2]
    curr_position = curr_pose[:2, 2]

# In thông tin các nodes và edges trong đồ thị
# print("Nodes:")
# for node, data in graph.nodes(data=True):
#     print(f"Node {node}: {data['pose']}")

# print("\nEdges:")
# for from_node, to_node, data in graph.edges(data=True):
#     print(f"Edge from {from_node} to {to_node}: {data['transform']}")  

Pose = list(graph.nodes(data=True))
Edge = list(graph.edges(data=True))


    
class PoseNode(object):
    def __init__(self, Id, pose):
        self.Id = Id
        self.pose = np.mat(pose).T # 3x1 matrix
        self.x = self.pose[0, 0]
        self.y = self.pose[1, 0]
        self.yaw = self.pose[2, 0]
        
        
class PoseEdge(object):
    def __init__(self, Id_from, Id_to, mean, info_matrix):
        self.Id_from = Id_from
        self.Id_to = Id_to
        self.mean = np.mat(mean).T # 3x1 matrix 
        self.info_matrix = info_matrix
        

# Khởi tạo PoseGraph gồm pose và edge           

pose = np.empty((0, 4))
for i in range(0, len(Pose) - 1, 1):
    index_node = np.array([[i]])
    trans_pose = np.array(mat2vec(Pose[i][1]['pose']).T)
    pose_i = np.append(index_node, trans_pose, axis=1)
    pose = np.concatenate((pose, pose_i), axis=0)
   

edge = np.empty((0, 11))
for j in range(0, len(Edge) - 1, 1):
    id_from = np.array([[Edge[j][0]]])
    id_to = np.array([[Edge[j][1]]])
    tran_edge_ij = np.array(mat2vec(Edge[j][2]['transform']).T)
    in4_array = np.array([[20, 0, 20, 100000, 0, 0]])
    edge_ij = np.concatenate((id_from, id_to, tran_edge_ij, in4_array), axis=1)
    edge = np.concatenate((edge, edge_ij), axis=0)
    





# Phần tối ưu PoseGraph bằng thuật toán Gauss-Newton

class PoseGraph(object):
    
    def __init__(self):
        self.node = [] # Pose nodes in graph
        self.edge = [] # Edge in graph
        
        
    def readGraph(self, pose, edge):
        for i in range(0, len(pose) - 1, 1):
            Id = pose[i][0]
            pose_ij = pose[i][1:4]
            self.node.append(PoseNode(Id, pose_ij))
            
        # self.node.append(PoseNode(Id, pose))
        #endfor
        #endwith
        
        self.n_node = len(self.node)
        # print('Verices loaded from: ', vertex_file)
        
        for j in range(0, len(edge) - 1, 1):
            edge_ij = edge[j]
            Id_from = edge_ij[0] # e.g. 1.0
            Id_to = edge_ij[1]   # e.g. 0.0
            mean = edge_ij[2:5]  # e.g. [-1.082078, -0.007851, -0.009693]
            info_matrix = np.mat([
                    [20, 0,  0], # e.g. [2.e+01 0.e+00 0.e+00]
                    [0, 20,  0], # e.g. [0.e+00 2.e+01 0.e+00]
                    [0, 0, 10000]  # e.g. [0.e+00 0.e+00 1.e+05]
                ])
            self.edge.append(PoseEdge(Id_from, Id_to, mean, info_matrix))
#             #endfor
#         #endwith
        
        self.n_edge = len(self.edge)
# #         print('Edges loaded from: ', edge_file)
                
            
    def linearize(self):
        print( 'Initializing H (informatin matrix) and b (information vector)...')
        self.H = np.mat(np.zeros((self.n_node*3, self.n_node*3)))
        self.b = np.mat(np.zeros((self.n_node*3, 1)))
            
        for edge_ij in self.edge:
            Id_i = edge_ij.Id_from # e.g. 1.0
            Id_j = edge_ij.Id_to   # e.g. 0.0
            i_idx = id2idx(int(Id_i)) # e.g. [3, 6]
            j_idx = id2idx(int(Id_j)) # e.g. [0, 3]
            
            node_i = self.node[int(Id_i)].pose # e.g. [[2.090063], [0.008002],  [0.015650]] # 3x1 matrix
            node_j = self.node[int(Id_j)].pose # e.g. [[1.008240], [-0.016781], [0.005957]] # 3x1 matrix
            
            # Local information matrix `Omega`
            Omega = edge_ij.info_matrix # 3x3 matrix
            
            # Pose representation matrix `X_i` and
            # Rotation matrix `R_i` on Vehicle_i coordinate
            X_i = vec2mat(node_i) # 3x3 matrix
            R_i = X_i[0:2, 0:2]   # 2x2 matrix
            
            # Pose representation matrix `X_j` on Vehicle_j coordinate
            X_j = vec2mat(node_j) # 3x3 matrix
            
            # Observation representation matrix `Z_ij` and
            # Rotation matrix `R_ij` on Vehicle_j coordinate
            Z_ij = vec2mat(edge_ij.mean) # 3x3 matrix
            R_ij = Z_ij[0:2, 0:2]        # 2x2 matrix
            
            # Error between edges `e`
            e = mat2vec(Z_ij.I * X_i.I * X_j) # 3x1 matrix
             
            s_i = X_i[1, 0] # sin(yaw_i)
            c_i = X_i[0, 0] # cos(yaw_i)
            
            # Differentail of `R_i` ... d(R_i)/d(yaw_i)
            dR_dyaw_i = np.mat([   
                [-s_i, -c_i],
                [c_i,  -s_i]
            ])
            
            # Robot position vector `t_i`, `t_j`
            t_i = node_i[0:2, 0] # 2*1 matrix, [x_i, y_i]
            t_j = node_j[0:2, 0] # 2*1 matrix, [x_j, y_j]
            
            # Separated Jacobian matrix `A_ij` which is regarding to `x_i`
            A = np.mat(np.zeros((3, 3))) # 3x3 matrix with all zeros
            A[0:2, 0:2] = -R_ij.T * R_i.T                    # Top left 2x2 elements
            A[0:2, 2:3] = R_ij.T * dR_dyaw_i.T * (t_j - t_i) # Top right 2x1 elements
            A[2:3, 0:3] = np.mat([0, 0, -1])                 # Bottom 1x3 elements
            
            # Separated Jacobian matrix `B_ij` which is regarding to `x_j`
            B = np.mat(np.zeros((3, 3))) # 3x3 matrix with all zeros
            B[0:2, 0:2] = R_ij.T * R_i.T    # Top left 2x2 elements
            B[0:2, 2:3] = np.mat([0, 0]).T  # Top right 2x1 elements
            B[2:3, 0:3] = np.mat([0, 0, 1]) # Bottom 1x3 elements
            
            # Information sub-matrix of the system `H_ii`, `H_ij`, `H_ji`, `H_jj`
            H_ii = A.T * Omega * A;    H_ij = A.T * Omega * B
            H_ji = B.T * Omega * A;    H_jj = B.T * Omega * B
          
            # Adding the sub-matrix into the information matrix of the system `H`
            self.H[i_idx[0]:i_idx[1], i_idx[0]:i_idx[1]]+=H_ii;  self.H[i_idx[0]:i_idx[1], j_idx[0]:j_idx[1]]+=H_ij
            self.H[j_idx[0]:j_idx[1], i_idx[0]:i_idx[1]]+=H_ji;  self.H[j_idx[0]:j_idx[1], j_idx[0]:j_idx[1]]+=H_jj
            
            # Information sub-vector of the system `b_i`,`b_j`
            b_i = A.T * Omega * e
            b_j = B.T * Omega * e
            
            # Adding the sub-vector into the information vector of the system `b`
            self.b[i_idx[0]:i_idx[1]] += b_i
            self.b[j_idx[0]:j_idx[1]] += b_j
        

    def solve(self):
        print( 'Pose: ', self.n_node, 'Edge: ', self.n_edge)
        
        # Add an Identity matrix to fix the first pose, `x0` and `y0`, as the origin
        self.H[0:3, 0:3] += np.eye(3)
        
        # Make copy of H to prevent overwriting original H
        H = self.H.copy()
        
        # Make sparse matrix of `H`
        #H_sparse = scipy.sparse.csc_matrix(H)
        H_sparse = ss.csc_matrix(H) # 3`n_node`x3`n_node` matrix
        
        # `H`^-1
        #H_sparse_inv = scipy.sparse.linalg.splu(H_sparse)
        H_sparse_inv = ssl.splu(H_sparse)
        
        # `dx` = -`H`^-1 * `b`
        dx = -H_sparse_inv.solve(self.b) # 3`n_node`x1 matrix
        
        # Reshape
        dx = dx.reshape([3, self.n_node], order='F')  # 3x`n_node` matrix
        
        # Update
        for i in range(self.n_node):
            self.node[i].pose += dx[:, i]
        
        
    def optimize(self, n_iter=1, visualize=False):
        for i in range(n_iter):
            print('Pose Graph Optimization, Iteration ', i+1)
            
            print( 'Linearizing...')
            self.linearize()
            
            print( 'Solving...')
            self.solve()
            
            print( 'Iteration', i+1, 'done.')
            
            # Visualize
            if visualize:
                plt.clf()
                x = [each_node.pose[0,0] for each_node in self.node]
                y = [each_node.pose[1,0] for each_node in self.node]
                plt.plot(x, y)
                plt.title('Iteration %d' %(i+1))
                plt.show()



# pg = PoseGraph()
# pg.readGraph(pose, edge)
# pg.optimize(5, True)



# Phần đang code lại thuật toán scan-to-map (chưa hoàn thiện)


class GridMap:
    def __init__(self, xlim, ylim, cell_size):
        self.xlim = xlim  # (xmin, xmax)
        self.ylim = ylim  # (ymin, ymax)
        self.cell_size = cell_size
        self.grid = {}  # Stores map ND for each cell (after first scan)
    
    def _get_cell_key(self, x, y):
        """Get the grid cell key for a given (x, y) coordinate."""
        i = int((x - self.xlim[0]) // self.cell_size)
        j = int((y - self.ylim[0]) // self.cell_size)
        return (i, j)
    
    def _init_cell(self, key):
        """Initialize a new cell with mean, covariance, and count."""
        return {
            'mean': np.zeros(2),
            'covariance': np.zeros((2, 2)),
            'count': 0
        }
    
    def _update_cell(self, cell, point):
        """Update the mean and covariance of a cell with a new point."""
        old_mean = cell['mean']
        old_cov = cell['covariance']
        count = cell['count']
        
        # Update the mean
        new_mean = (old_mean * count + point) / (count + 1)
        
        # Update the covariance (incremental covariance calculation)
        new_cov = (old_cov * count + np.outer(point - old_mean, point - old_mean)) / (count + 1)
        
        # Update the cell with new mean, covariance, and count
        cell['mean'] = new_mean
        cell['covariance'] = new_cov
        cell['count'] += 1
    
    def add_scan(self, scan):
        """Add a new scan to the grid map."""
        for point in scan:
            x, y = point
            cell_key = self._get_cell_key(x, y)
            
            if cell_key not in self.grid:
                self.grid[cell_key] = self._init_cell(cell_key)
            
            self._update_cell(self.grid[cell_key], point)

    def get_grid(self):
        """Return the grid map."""
        return self.grid

def kl_divergence(mean1, cov1, mean2, cov2):
    """Calculate the KL divergence between two 2D Gaussian distributions."""
    cov2_inv = np.linalg.inv(cov2)
    term1 = np.trace(np.dot(cov2_inv, cov1))
    term2 = np.dot((mean2 - mean1).T, np.dot(cov2_inv, (mean2 - mean1)))
    term3 = np.log(np.linalg.det(cov2) / np.linalg.det(cov1))
    return 0.5 * (term1 + term2 - 2 + term3)

# Initialize the grid map
grid_map = GridMap(xlim=(-1000, 1000), ylim=(-1000, 1000), cell_size=10)

# Example: Take the first scan from M (assume M is already defined and contains transformed scans)
first_scan = M[0]  # First scan in G coordinate after ICP
grid_map.add_scan(first_scan)  # Add the first scan (this builds the initial map ND)

# Get the updated grid map after first scan
grid = grid_map.get_grid()

# Now, process the second scan (M[1])
second_scan = M[1]  # Get the second scan in G coordinate after ICP
new_scan_grid_map = GridMap(xlim=(-1000, 1000), ylim=(-1000, 1000), cell_size=10)
new_scan_grid_map.add_scan(second_scan)  # Add second scan to another grid map (scan ND)

new_scan_grid = new_scan_grid_map.get_grid()

# Print the mean, covariance, and count for each cell after the first scan, and then calculate D_{KL}
print("Results after inputting second scan:")
for key, cell in grid.items():
    map_mean = cell['mean']
    map_cov = cell['covariance']
    map_count = cell['count']

    # Check if the new scan has a point in the same cell
    if key in new_scan_grid:
        scan_cell = new_scan_grid[key]
        scan_mean = scan_cell['mean']
        scan_cov = scan_cell['covariance']
        scan_count = scan_cell['count']

        # Compute KL divergence between the map ND and scan ND
        try:
            d_kl = kl_divergence(map_mean, map_cov, scan_mean, scan_cov)
        except np.linalg.LinAlgError:
            d_kl = float('inf')  # Handle singular matrix issues
        
        print(f"Cell {key}: Map Mean = {map_mean}, Map Covariance = {map_cov}, Map Count = {map_count}")
        print(f"            Scan Mean = {scan_mean}, Scan Covariance = {scan_cov}, Scan Count = {scan_count}, KL Divergence = {d_kl}")
    else:
        print(f"Cell {key}: Map Mean = {map_mean}, Map Covariance = {map_cov}, Map Count = {map_count}")
        print(f"            No corresponding scan ND in this cell.")



plt.figure()

for i, Mi in enumerate(M):
    plt.scatter(Mi[:, 0], Mi[:, 1], s=1, color='b')

    # Vẽ mũi tên 
    start_x = Mi[0, 0]
    start_y = Mi[0, 1]
    pose = graph.nodes[i]['pose']
    angle = np.arctan2(pose[1, 0], pose[0, 0])
    dx = np.cos(angle)
    dy = np.sin(angle)
    plt.quiver(start_x, start_y, dx, dy, angles='xy', scale_units='xy', scale=0.2, color='r')


plt.title('Map')
plt.xlim(-1500, 1500)
plt.ylim(-1500, 1500)
plt.grid(True)
plt.xlabel('X')
plt.ylabel('Y')
plt.show()  