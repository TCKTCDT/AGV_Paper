import numpy as np
import matplotlib.pyplot as plt
from data import *


scan1_path = "data/static_data/scan0.txt"
scan2_path = "data/static_data/scan1.txt"

scan1 = load_data_file(scan1_path)
scan2 = load_data_file(scan2_path)

print(scan1)

# === Plot 2 scan cạnh nhau ===
fig, axes = plt.subplots(1, 2, figsize=(10, 5))
axes = axes.ravel()  # flatten mảng axes

# --- Scan 1 ---
axes[0].scatter(scan1[:, 0], scan1[:, 1], s=3, c='blue')
axes[0].set_title("Scan 1 (scan0)")
axes[0].set_xlabel("x (m)")
axes[0].set_ylabel("y (m)")
axes[0].set_aspect('equal', 'box')
axes[0].grid(True)

# --- Scan 2 ---
axes[1].scatter(scan2[:, 0], scan2[:, 1], s=3, c='green')
axes[1].set_title("Scan 2 (scan1)")
axes[1].set_xlabel("x (m)")
axes[1].set_ylabel("y (m)")
axes[1].set_aspect('equal', 'box')
axes[1].grid(True)

plt.tight_layout()
plt.show()

# plt.figure(figsize=(6,6))
# plt.scatter(scan1[:,0], scan1[:,1], s=0.5, c='blue', label='scan0')
# plt.scatter(scan2[:,0], scan2[:,1], s=0.5, c='red', label='scan1')
# plt.gca().set_aspect('equal', 'box')
# plt.legend()
# plt.grid(True)
# plt.show()





































# import numpy as np
# import matplotlib.pyplot as plt

# # ======================
# # HÀM ODR FIT ĐƯỜNG THẲNG
# # ======================
# def odr_fit(data):  # orthogonal distance regression; data is an (n x d) matrix
#     data_mean = np.mean(data, axis=0)
#     _, _, V = np.linalg.svd(data - data_mean)  # singular value decomposition
#     return -V[1, 0] * -1, V[1, 1] * 1, np.dot(data_mean, V[1]) * -1 # numbers a, b, c mustn't get too small

# # ======================
# # DỮ LIỆU MẪU
# # ======================
# np.random.seed(0)

# # Tạo dữ liệu dọc theo đường y = 0.5x + 2 với nhiễu nhỏ
# x = np.linspace(-5, 5, 10)
# y = 0.5 * x + 2 + np.random.normal(scale=0.05, size=x.shape)

# points = np.column_stack((x, y))
# mean_old = np.mean(points, axis = 0)
# old_cov = np.cov(points, rowvar = False)

# newpoint = np.array([[5.5, 4.8]])
# new_points = np.append(points, newpoint, axis = 0)
# new_mean = mean_old + (newpoint - mean_old) / (len(points) + 1)
# new_cov = old_cov * (len(points) - 1) / len(points) + np.outer((newpoint - mean_old), (newpoint - new_mean).T) / len(points)


# # Bước 2: Tính lại vector chính (chỉ 2x2 => rất nhanh)
# _, _, V1 = np.linalg.svd(old_cov)
# v1 = V1[1]  # vector vuông góc với hướng chính

# a1, b1 = -v1[0] * -1, v1[1] * 1
# c1 = np.dot(mean_old, v1) * -1
# line_params = (a1, b1, c1)


# _, _, V_new = np.linalg.svd(new_cov)
# v_new = V_new[1]  # vector vuông góc với hướng chính

# a_new, b_new = -v_new[0] * -1, v_new[1] * 1
# c_new = np.dot(mean_old, v1) * -1
# line_params_new = (a_new, b_new, c_new)


# data = np.array([[1, 2, 3],
#                  [4, 5, 6]])
# print(data[1])
# print(np.shape(data[1]))
# print(type(np.shape(data[1])))



# # print("new point shape = ", np.shape(newpoint))
# # print("old mean = ", mean_old)
# # print("new mean = ", new_mean)
# # print("new mean (auto) = ", np.mean(new_points, axis = 0))
# # print("Cov old \n = ", old_cov)
# # print("Cov new \n = ", new_cov)
# # print("new cov (auto) \n = ", np.cov(new_points, rowvar = False))
# # print("old data \n = ", points)
# # print("old data shape = ", np.shape(points))
# # print("new data \n = ", new_points)
# # print("new data shape = ", np.shape(new_points))


# # Fit đường thẳng
# a, b, c = odr_fit(new_points)
# print(f"a = {a}, b = {b}, c = {c}")
# print(f"a_new = {a_new}, b_new = {b_new}, c_new = {c_new}")

# # ======================
# # VẼ ĐỒ THỊ
# # ======================
# # Tạo lưới x để vẽ đường thẳng
# x_vals = np.linspace(-5, 5, 100)
# # Phương trình đường: a*x + b*y + c = 0 → y = (-a*x - c)/b
# y_vals = (-a * x_vals - c) / b

# # Vẽ các điểm dữ liệu
# plt.scatter(points[:, 0], points[:, 1], color='red', label='Data points', zorder=3)

# # Vẽ đường thẳng ODR
# plt.plot(x_vals, y_vals, 'b-', label='ODR fit line')

# # Cài đặt hiển thị
# plt.axis('equal')
# plt.xlabel('X')
# plt.ylabel('Y')
# plt.title('Orthogonal Distance Regression (ODR) Line Fit')
# plt.legend()
# plt.grid(True)
# # plt.show()
