# THAY ĐỔI THÊM IN DỮ LIỆU FRAME

## Mô tả
Đã thêm tính năng in toàn bộ dữ liệu frame trước khi lưu vào file, bao gồm:
- Distances (khoảng cách) 
- Angles (góc)
- Qualities (chất lượng)

## Các thay đổi được thực hiện

### 1. Thêm biến global mới
```matlab
global frame_qualities;
frame_qualities    = [];       % Quality của frame hiện tại
```

### 2. Cập nhật thu thập dữ liệu trong `read_data()`
```matlab
% Thêm vào frame hiện tại
frame_angles = [frame_angles; angle_deg];      
frame_distances = [frame_distances; dist_mm];  
frame_qualities = [frame_qualities; q_raw];    % THÊM MỚI
frame_count = frame_count + 1;
```

### 3. Cập nhật reset frame
```matlab
% Reset frame
frame_angles = [];
frame_distances = [];
frame_qualities = [];           % THÊM MỚI
frame_count = 0;
last_angle = -999;
```

### 4. Cải thiện hàm in dữ liệu trong `save_and_process_frame()`
```matlab
% --- IN DỮ LIỆU FRAME SAU MỖI LẦN ĐỌC ĐỦ ---
fprintf('\n=================== FRAME %d (%d diem) ===================\n', scan_file_counter, length(frame_angles));
fprintf('  STT    Goc(deg)    Khoang_cach(mm)    Quality\n');
fprintf('--------------------------------------------------\n');

% In lần lượt tất cả điểm của frame
for i = 1:length(frame_angles)
    fprintf(' %3d    %8.2f      %10.1f         %3.0f\n', ...
        i, frame_angles(i), frame_distances(i), frame_qualities(i));
end
fprintf('--------------------------------------------------\n');
fprintf('Tong cong: %d diem da luu vao file %s\n\n', length(frame_angles), filename);
```

### 5. Cập nhật tất cả các hàm reset
- `Con_device()`: Thêm `frame_qualities = [];`
- `Dis_device()`: Thêm `frame_qualities = [];` 
- `Stop_device()`: Thêm `frame_qualities = [];`

## Định dạng hiển thị mới

Khi mỗi frame 850 điểm được thu thập xong, hệ thống sẽ in ra:

```
=================== FRAME 1 (850 diem) ===================
  STT    Goc(deg)    Khoang_cach(mm)    Quality
--------------------------------------------------
   1      0.00        1500.0           15
   2      0.30        1502.5           16
   3      0.60        1505.0           14
   ...
  850    359.70       1600.0           18
--------------------------------------------------
Tong cong: 850 diem da luu vao file lidar_scan_1.txt
```

## Lợi ích

1. **Theo dõi chi tiết**: Xem tất cả dữ liệu thô được thu thập
2. **Debug dễ dàng**: Kiểm tra quality và tính liên tục của dữ liệu
3. **Đánh giá chất lượng**: Theo dõi quality của từng điểm LIDAR
4. **Kiểm tra góc**: Xác nhận việc lọc góc 0.3° hoạt động đúng

## Verification
- 13 references to `frame_qualities` đã được thêm vào code
- Quality collection, reset và printing đều được thực hiện đúng
- Tất cả modifications đã được áp dụng thành công