clear;
clc;

%% ================== CẤU HÌNH & BIẾN TOÀN CỤC ==================

% Định dạng dữ liệu LIDAR gửi từ ESP32:
% Mỗi điểm: 4 byte = [angle_L][angle_H][dist_L][dist_H]
%  - angle_raw / 10 = góc (độ), 0–360
%  - dist_raw       = khoảng cách (mm), 0–6000

global NUM_LIDAR_POINTS DATA_PACKET_SIZE;
global LIDAR_POINT_SIZE LIDAR_MAX_DISTANCE MAX_STORED_POINTS;
global obj connector;
global lidar_state HC12_state;
global angles distances qualities timestamps;
global h_plot_all h_plot_current;
global last_error point_count;
global alpha_values;
global data_buffer;
global manual_command_sent;
global key;
global pwm_data_buffer pwm_total1 pwm_total2;
global delta_angle distance_threshold;

% Cấu hình cho gói dữ liệu 4-byte
NUM_LIDAR_POINTS   = 55;       % số điểm mỗi gói
DATA_PACKET_SIZE   = 220;      % 55 điểm * 4 byte = 220 byte
delta_angle        = 360 / 855;
distance_threshold = 6000;

LIDAR_POINT_SIZE   = 4;        % 4 byte mỗi điểm
LIDAR_MAX_DISTANCE = 6000;     % mm
MAX_STORED_POINTS  = 1500;     % số điểm tối đa lưu để vẽ

% Trạng thái & dữ liệu
connector          = struct('a',[],'c',[],'hc12',[]);
lidar_state        = 0;        % 0: dừng, 1: chạy, 2: tạm dừng (nếu dùng)
HC12_state         = 0;        % 0: chưa kết nối HC-12, 1: đã kết nối

angles             = [];
distances          = [];
qualities          = [];       % lưu quality (0–20) nếu cần dùng sau
timestamps         = [];
alpha_values       = [];
h_plot_all         = [];
h_plot_current     = [];
last_error         = "";
point_count        = 0;
data_buffer        = uint8([]); % buffer dữ liệu LIDAR thô

manual_command_sent = false;   % mode Manual: tránh gửi trùng lệnh
key                 = struct("up",0,"down",0,"left",0,"right",0);

% PWM cho autoDrive (nếu FW có gửi)
pwm_data_buffer = uint8([]);
pwm_total1      = 0;
pwm_total2      = 0;

obj = struct(); % sẽ gán field dần ở phần GUI


%% ================== TẠO GIAO DIỆN ==================

obj.figure = uifigure( ...
    'Position',      [500 200 360 410], ...
    'KeyPressFcn',   @keyPressCallback, ...
    'KeyReleaseFcn', @keyReleaseCallback, ...
    'Name',          'Quadrup Control');

% Danh sách BLE
obj.BLE_list = uidropdown(obj.figure, ...
    'Position', [18 40 100 22], ...
    'Items',    {}, ...
    'Tooltip',  'Chọn thiết bị BLE');

% Nút HC-12
obj.HC12_Connect = uibutton(obj.figure, ...
    'Position',        [274 130 70 22], ...
    'Text',            'HC12', ...
    'ButtonPushedFcn', @Con_HC12);

% Nút Scan BLE
obj.Scan = uibutton(obj.figure, ...
    'Position',        [126 40 70 22], ...
    'Text',            'Scan', ...
    'ButtonPushedFcn', @Scan_device);

% Nút kết nối BLE (Lidar)
obj.Connect = uibutton(obj.figure, ...
    'Position',        [200 40 70 22], ...
    'Text',            'Lidar', ...
    'ButtonPushedFcn', @Con_device);

% Nút ngắt BLE
obj.Disconnect = uibutton(obj.figure, ...
    'Position',        [274 40 70 22], ...
    'Text',            'Disconnect', ...
    'ButtonPushedFcn', @Dis_device);

% Chọn chế độ điều khiển
obj.Mode_list = uidropdown(obj.figure, ...
    'Position', [18 10 100 22], ...
    'Items',    {'Manual'; 'Simple drive'; 'Auto Drive'}, ...
    'Value',    'Manual');

% Nút Run
obj.Run = uibutton(obj.figure, ...
    'Position',        [126 10 70 22], ...
    'Text',            'Run', ...
    'ButtonPushedFcn', @Run_device, ...
    'Interruptible',   'on');

% Nút Pause (kiểu state như bản gốc)
obj.Pause = uibutton(obj.figure, 'state', ...
    'Position',        [200 10 70 22], ...
    'Text',            'Pause', ...
    'Enable',          'off', ...
    'ValueChangedFcn', @Pause_device);

% Nút Stop
obj.Stop = uibutton(obj.figure, ...
    'Position',        [274 10 70 22], ...
    'Text',            'Stop', ...
    'Enable',          'off', ...
    'ButtonPushedFcn', @Stop_device);

% Ô nhập Manual: Direction / Speed
uilabel(obj.figure, 'Text','Direction:','Position',[18 70 70 22]);
obj.dir = uieditfield(obj.figure,'numeric', ...
    'Position',[92 70 70 22]);

uilabel(obj.figure,'Text','Speed:','Position',[18 100 70 22]);
obj.speed = uieditfield(obj.figure,'numeric', ...
    'Position',[92 100 70 22]);

% Ô nhập Manual: Angle / Distance
uilabel(obj.figure, 'Text','Angle:','Position',[200 70 70 22]);
obj.angle = uieditfield(obj.figure,'numeric', ...
    'Position',[274 70 70 22]);

uilabel(obj.figure,'Text','Distance:','Position',[200 100 70 22]);
obj.distance = uieditfield(obj.figure,'numeric', ...
    'Position',[274 100 70 22]);

% Trục polar hiển thị bản đồ LIDAR
obj.ax = polaraxes(obj.figure);
obj.ax.Units             = 'pixels';
obj.ax.Position          = [45, 150, 282, 234];
obj.ax.RLim              = [0, 5000];
obj.ax.ThetaDir          = 'clockwise';      % Góc tăng theo chiều kim đồng hồ
obj.ax.ThetaZeroLocation = 'right';          % 0° hướng sang phải
title(obj.ax, 'Robot Polar Map');


%% ================== CALLBACK NÚT & PHÍM ==================

function Scan_device(~, ~)
    % Quét BLE và auto chọn "Quadrup" nếu tìm thấy
    global obj;
    list = blelist;
    idx  = find(strcmp(list.Name, "Quadrup"), 1);
    if ~isempty(idx)
        obj.BLE_list.Items = "Quadrup";
        obj.BLE_list.Value = "Quadrup";
        disp("Đã tìm thấy thiết bị Quadrup.");
    else
        disp("Không tìm thấy thiết bị Quadrup.");
    end
end

function Con_HC12(src, ~)
    % Kết nối / ngắt kết nối module HC-12
    global connector obj last_error HC12_state;

    try
        if HC12_state == 0
            % Đóng kết nối cũ nếu còn
            if isfield(connector,'hc12') && ~isempty(connector.hc12)
                try
                    delete(connector.hc12);
                catch
                end
                connector.hc12 = [];
            end

            % Mở cổng (cập nhật COM cho đúng máy)
            port = "COM11";
            baud = 9600;
            connector.hc12 = serialport(port, baud);
            configureTerminator(connector.hc12, "LF");
            flush(connector.hc12);

            disp("HC-12 connected.");
            HC12_state     = 1;
            obj.Run.Enable = 'on';
            src.Text       = 'Disconnect';
            last_error     = "";

        else
            % Ngắt kết nối
            if isfield(connector,'hc12') && ~isempty(connector.hc12)
                try
                    delete(connector.hc12);
                catch
                end
            end
            connector.hc12 = [];
            HC12_state     = 0;
            obj.Run.Enable = 'off';
            src.Text       = 'HC12';
            disp("HC-12 disconnected.");
        end

    catch err
        last_error = "Lỗi HC-12: " + err.message;
        disp(last_error);
        HC12_state = 0;
        src.Text   = 'HC12';
    end
end

function Con_device(~, ~)
    % Kết nối BLE với robot (LIDAR)
    global obj connector lidar_state;
    global angles distances qualities timestamps;
    global h_plot_all h_plot_current;
    global last_error data_buffer;

    % Ngắt kết nối cũ nếu có
    if ~isempty(connector.a)
        connector.a = [];
        connector.c = [];
        disp("Đã ngắt BLE cũ.");
    end

    try
        devName    = obj.BLE_list.Value;
        connector.a = ble(devName);
        connector.c = characteristic(connector.a, ...
            "a15b89c6-1042-4c05-af06-52bb41e51c1e", ...
            "a15b89c6-1042-4c05-af06-52bb41e51c1e");

        subscribe(connector.c); % Nhận notify

        disp("BLE connected & subscribed.");

        % Reset trạng thái
        obj.Run.Enable   = 'on';
        obj.Pause.Enable = 'off'; obj.Pause.Value = 0;
        obj.Stop.Enable  = 'off';

        lidar_state      = 0;
        angles           = [];
        distances        = [];
        qualities        = [];
        timestamps       = [];
        h_plot_all       = [];
        h_plot_current   = [];
        data_buffer      = uint8([]);
        last_error       = "";

    catch err
        connector.a = [];
        connector.c = [];
        last_error  = "Lỗi kết nối BLE: " + err.message;
        disp(last_error);
    end
end

function Dis_device(~, ~)
    % Ngắt BLE & reset dữ liệu LIDAR
    global connector obj lidar_state;
    global angles distances qualities timestamps;
    global h_plot_all h_plot_current;
    global last_error data_buffer;

    if ~isempty(connector.a)
        connector.a = [];
        connector.c = [];
        disp("BLE disconnected.");
    end

    lidar_state      = 0;
    angles           = [];
    distances        = [];
    qualities        = [];
    timestamps       = [];
    h_plot_all       = [];
    h_plot_current   = [];
    data_buffer      = uint8([]);
    last_error       = "";

    obj.Run.Enable   = 'on';
    obj.Pause.Enable = 'off'; obj.Pause.Value = 0;
    obj.Stop.Enable  = 'off';

    cla(obj.ax);
end

function Run_device(~, ~)
    % Bấm Run: bật chế độ đang chọn
    global lidar_state obj manual_command_sent;
    lidar_state         = 1;
    manual_command_sent = false;

    obj.Run.Enable   = 'off';
    obj.Pause.Enable = 'on';
    obj.Stop.Enable  = 'on';

    action();
end

function Pause_device(~, ~)
    % Pause/Resume nếu bạn muốn dùng trạng thái 2
    global lidar_state obj;
    if lidar_state == 1 || lidar_state == 2
        if obj.Pause.Value
            lidar_state = 2;
        else
            lidar_state = 1;
        end
    end
end

function Stop_device(~, ~)
    % Dừng hẳn, reset mọi thứ
    global lidar_state obj;
    global angles distances qualities timestamps;
    global h_plot_all h_plot_current;
    global last_error data_buffer manual_command_sent;

    lidar_state         = 0;
    manual_command_sent = false;

    angles           = [];
    distances        = [];
    qualities        = [];
    timestamps       = [];
    h_plot_all       = [];
    h_plot_current   = [];
    data_buffer      = uint8([]);
    last_error       = "";

    obj.Run.Enable   = 'on';
    obj.Pause.Enable = 'off'; obj.Pause.Value = 0;
    obj.Stop.Enable  = 'off';

    cla(obj.ax);
end

function keyPressCallback(~, event)
    % Bàn phím W/A/S/D cho Simple drive
    global lidar_state key;
    if lidar_state == 1
        switch event.Key
            case 'w', key.up    = 1;
            case 's', key.down  = 1;
            case 'a', key.left  = 1;
            case 'd', key.right = 1;
        end
    end
end

function keyReleaseCallback(~, event)
    % Nhả phím
    global lidar_state key;
    if lidar_state == 1
        switch event.Key
            case 'w', key.up    = 0;
            case 's', key.down  = 0;
            case 'a', key.left  = 0;
            case 'd', key.right = 0;
        end
    end
end


%% ================== ĐIỀU HƯỚNG THEO CHẾ ĐỘ ==================

function action()
    global obj;
    switch obj.Mode_list.Value
        case 'Manual'
            Manual();
        case 'Simple drive'
            simple_drive();
        case 'Auto Drive'
            autoDrive();
    end
end


%% ================== ĐỌC DỮ LIỆU LIDAR (4 BYTE / POINT) ==================

function read_data()
    global connector data_buffer;
    global angles distances qualities timestamps alpha_values;
    global last_error point_count;
    global NUM_LIDAR_POINTS DATA_PACKET_SIZE;
    global LIDAR_MAX_DISTANCE MAX_STORED_POINTS delta_angle;
    global obj;

    % Không có characteristic BLE hợp lệ -> thoát
    if isempty(connector.c) || ~isvalid(connector.c)
        last_error = "Lỗi: Đặc tính BLE rỗng hoặc không hợp lệ";
        return;
    end

    % Đọc block mới
    try
        new_data = read(connector.c);      % uint8
        if isempty(new_data)
            return;
        end
        new_data = uint8(new_data(:)');    % đảm bảo vector hàng
    catch err
        if contains(err.message, 'disconnected')
            disp('BLE đã ngắt kết nối, đang thử kết nối lại...');
            Con_device([], []);
        else
            last_error = "Lỗi khi đọc dữ liệu BLE: " + err.message;
        end
        return;
    end

    % Khởi tạo data_buffer nếu rỗng
    if isempty(data_buffer)
        data_buffer = uint8([]);
    end

    % Ghép vào buffer
    data_buffer = [data_buffer, new_data]; %#ok<AGROW>

    % Xử lý các gói dữ liệu hoàn chỉnh từ bộ đệm
    while length(data_buffer) >= DATA_PACKET_SIZE
        % Lấy gói dữ liệu (220 byte cho 55 điểm)
        data = data_buffer(1:DATA_PACKET_SIZE);

        % Xử lý gói dữ liệu
        max_points = 1500;
        valid_points = 0;
        
        % Khởi tạo mảng tạm nếu chưa có
        if ~isfield(obj, 'a_value') || ~isfield(obj, 'd_value')
            obj.a_value = zeros(1, NUM_LIDAR_POINTS);
            obj.d_value = zeros(1, NUM_LIDAR_POINTS);
        end
        
        for i = 0:(NUM_LIDAR_POINTS - 1)
            angle_bytes = uint8(data(1+i*4:2+i*4)); % 2 byte cho góc
            distance_bytes = uint8(data(3+i*4:4+i*4)); % 2 byte cho khoảng cách
            obj.a_value(i+1) = double(typecast(angle_bytes, 'uint16')) / 10;
            obj.d_value(i+1) = double(typecast(distance_bytes, 'uint16'));
            
            % Lọc và thêm điểm hợp lệ
            if obj.a_value(i+1) >= 0 && obj.a_value(i+1) <= 360 && ...
               obj.d_value(i+1) > 0 && obj.d_value(i+1) <= LIDAR_MAX_DISTANCE
            
                % Nếu chưa có điểm nào thì thêm luôn điểm đầu tiên
                if isempty(angles)
                    angles = [angles; obj.a_value(i+1)];
                    distances = [distances; obj.d_value(i+1)];
                    timestamps = [timestamps; now()];
                    alpha_values = [alpha_values; 1.0];
                    valid_points = valid_points + 1;
                    point_count = point_count + 1;
                else
                    % Chỉ thêm nếu góc mới cách góc gần nhất ít nhất delta_angle
                    if abs(obj.a_value(i+1) - angles(end)) >= 0.3 
                        angles = [angles; obj.a_value(i+1)];
                        distances = [distances; obj.d_value(i+1)];
                        timestamps = [timestamps; now()];
                        alpha_values = [alpha_values; 1.0];
                        valid_points = valid_points + 1;
                        point_count = point_count + 1;
                    end
                end
            end
        end

        % Giới hạn số điểm lưu trữ
        if length(angles) > max_points
            angles = angles(end-max_points+1:end);
            distances = distances(end-max_points+1:end);
            timestamps = timestamps(end-max_points+1:end);
            alpha_values = alpha_values(end-max_points+1:end);
        end

        % Cập nhật giá trị alpha
        num_points = length(alpha_values);
        if num_points > 1
            alpha_values = linspace(0.5, 1.0, num_points)';
        end
        
        % In toàn bộ dữ liệu khi đủ 855 điểm và gọi Python
        if length(angles) >= 855
            [angles, sort_idx] = sort(angles);
            distances   = distances(sort_idx);
            timestamps  = timestamps(sort_idx);
            alpha_values = alpha_values(sort_idx);
            data_matrix = [angles, distances];
            
            fprintf('%.3f - LIDAR đủ 855 điểm:\n', toc);
            disp(table((1:length(angles))', angles, distances, ...
                'VariableNames', {'Index', 'Angle_deg', 'Distance_mm'}));
            
            % Ghi file dữ liệu
            try
                % Xác định thư mục project
                project_root = fileparts(fileparts(mfilename('fullpath')));
                target_dir = fullfile(project_root, 'data', 'real_data');
                
                % Tạo thư mục nếu chưa tồn tại
                if ~exist(target_dir, 'dir')
                    mkdir(target_dir);
                end

                % Tìm file theo mẫu lidar_scan_<n>.txt và lấy index lớn nhất
                files = dir(fullfile(target_dir, 'lidar_scan_*.txt'));
                max_idx = 0;
                for k = 1:length(files)
                    tk = regexp(files(k).name, '^lidar_scan_(\d+)\.txt$', 'tokens', 'once');
                    if ~isempty(tk)
                        idx = str2double(tk{1});
                        if ~isnan(idx) && idx > max_idx
                            max_idx = idx;
                        end
                    end
                end
                next_idx = max_idx + 1;
                
                % Tên file theo index tiếp theo
                fname = fullfile(target_dir, sprintf('lidar_scan_%d.txt', next_idx));

                % Ghi ma trận 2 cột (angle, distance) phân cách tab
                writematrix(data_matrix, fname, 'Delimiter', '\t');
                fprintf('%.3f - Saved LIDAR data to %s\n', toc, fname);
            catch err
                fprintf('%.3f - Error saving LIDAR data: %s\n', toc, err.message);
            end
            
            % Gọi Python để xử lý line extraction
            try
                result = pyrunfile("algorithms/main.py", "result", "data", double(data_matrix));
                
                % Truy cập kết quả
                seed_segments = result{'seed_segments'};
                line_segments = result{'line_segments'};
                line_endpoints = double(result{'line_endpoints'});
                
                % Hiển thị thông tin
                fprintf('Số seed segments: %d\n', length(seed_segments));
                fprintf('Số line segments: %d\n', length(line_segments));
                fprintf('Số line endpoints: %d\n', size(line_endpoints, 1));
                
                % Truy cập từng seed segment
                for i = 1:length(seed_segments)
                    seed = seed_segments{i};
                    fprintf('Seed %d: start=%d, end=%d, points=%d\n', ...
                        seed{'index'}, seed{'start_idx'}, seed{'end_idx'}, seed{'num_points'});
                end
            catch err
                fprintf('%.3f - Error calling Python: %s\n', toc, err.message);
            end
            
            % Reset dữ liệu sau khi xử lý
            angles = [];
            distances = [];
        end

        % Loại bỏ gói đã xử lý khỏi bộ đệm
        data_buffer = data_buffer(DATA_PACKET_SIZE+1:end);
    end
end


%% ================== GỬI DỮ LIỆU QUA HC-12 ==================

function send_data(v, w)
    global connector last_error;

    try
        if ~isfield(connector,'hc12') || isempty(connector.hc12) || ~isvalid(connector.hc12)
            last_error = "Error: HC12 not connected or invalid";
            disp(last_error);
            return;
        end

        % Giới hạn phạm vi giá trị (-8.0 đến +8.0)
        v = max(min(v, 8.0), -8.0);
        w = max(min(w, 8.0), -8.0);

        % Mã hóa theo quy tắc ESP32: value = (data + 80)
        val = uint8([170, uint8(w + 80), uint8(v + 80), 85]);

        % Gửi qua HC-12
        write(connector.hc12, val, "uint8");
        fprintf('Sent packet: [AA %02X %02X 55] | v = %.2f, w = %.2f\n', ...
            val(2), val(3), v, w);

    catch err
        last_error = "Error sending via HC12: " + err.message;
        disp(last_error);
    end
end


%% ================== MANUAL MODE ==================

function Manual()
    global obj lidar_state manual_command_sent;
    global h_plot_all h_plot_current;

    fprintf('%.3f - Debug: Entered Manual mode\n', toc);
    obj.Pause.Enable = 'off';
    hold(obj.ax, "on");
    obj.ax.RLim              = [0, 5000];
    obj.ax.ThetaDir          = 'clockwise';
    obj.ax.ThetaZeroLocation = 'right';

    % Kiểm tra và tạo lại axes nếu không hợp lệ
    if ~isvalid(obj.ax)
        fprintf('%.3f - Error: Polar axes invalid, recreating\n', toc);
        obj.ax = polaraxes(obj.figure);
        obj.ax.Units             = 'pixels';
        obj.ax.RLim              = [0, 5000];
        obj.ax.ThetaDir          = 'clockwise';
        obj.ax.ThetaZeroLocation = 'right';
        obj.ax.Position          = [45, 150, 282, 234];
        title(obj.ax, 'Robot Polar Map');
    end

    % Tạo scatter nếu chưa có
    if isempty(h_plot_all) || ~isvalid(h_plot_all)
        h_plot_all = polarscatter(obj.ax, 0, 0, 6, 'b', 'Marker','o','LineWidth',1);
        set(h_plot_all, 'AlphaData', 0.1);
    end
    if isempty(h_plot_current) || ~isvalid(h_plot_current)
        h_plot_current = polarscatter(obj.ax, 0, 0, 10, 'r', 'Marker','o','MarkerFaceColor','r');
        set(h_plot_current, 'AlphaData', 1.0);
    end

    % Loop chính cho Manual mode
    while lidar_state == 1
        read_data();
        hold(obj.ax, "on");
        update_plot();
        figure(obj.figure);
        pause(0.1);
    end

    obj.Pause.Enable = 'on';
    hold(obj.ax, "off");
end


%% ================== SIMPLE DRIVE MODE ==================

function simple_drive()
    global obj lidar_state HC12_state key;
    global h_plot_all h_plot_current;

    obj.Pause.Enable = 'off';
    hold(obj.ax, "on");
    obj.ax.RLim              = [0, 5000];
    obj.ax.ThetaDir          = 'clockwise';
    obj.ax.ThetaZeroLocation = 'right';

    if isempty(h_plot_all) || ~isvalid(h_plot_all)
        h_plot_all = polarscatter(obj.ax, 0, 0, 6, 'b', 'Marker','o','LineWidth',1);
        set(h_plot_all, 'AlphaData', 0.1);
    end
    if isempty(h_plot_current) || ~isvalid(h_plot_current)
        h_plot_current = polarscatter(obj.ax, 0, 0, 10, 'r', 'Marker','o','MarkerFaceColor','r');
        set(h_plot_current, 'AlphaData', 1.0);
    end

    % Loop chính: đọc LIDAR + gửi lệnh theo phím nhấn
    while lidar_state == 1 || HC12_state == 1
        % Đọc dữ liệu LIDAR nếu đang bật
        if lidar_state == 1
            read_data();
            update_plot();
        end

        % Gửi dữ liệu điều khiển nếu HC12 đã kết nối
        if HC12_state == 1
            v = (key.up   - key.down)  * obj.speed.Value;
            w = (key.right- key.left)  * obj.angle.Value;
            send_data(v, w);
        end

        figure(obj.figure);
        drawnow;
        pause(0.1);
    end

    % Reset phím sau khi thoát
    key = struct("up",0,"down",0,"left",0,"right",0);
    obj.Pause.Enable = 'on';
    hold(obj.ax, "off");
end


%% ================== AUTO DRIVE MODE ==================

function autoDrive()
    global lidar_state;
    fprintf('%.3f - Debug: Entered Auto Drive\n', toc);
    % Ở đây bạn có thể cài thuật toán tự hành:
    % đọc LIDAR, đọc PWM, ra quyết định...
    while lidar_state == 1
        pwm_read();
        pause(0.1);
    end
end


%% ================== ĐỌC PWM (NẾU FIRMWARE GỬI) ==================

function pwm_read()
    global connector pwm_data_buffer pwm_total1 pwm_total2 last_error;

    if isempty(connector.c) || ~isvalid(connector.c)
        return;
    end

    try
        new_data = read(connector.c);
        if isempty(new_data)
            fprintf('%.3f - Debug: Không nhận được dữ liệu PWM\n', toc);
            return;
        end
        new_data = uint8(new_data(:)');
        fprintf('%.3f - Debug: Nhận được %d byte PWM: %s\n', toc, length(new_data), mat2str(new_data));
    catch err
        if contains(err.message, 'disconnected')
            disp('BLE ngắt kết nối, đang thử kết nối lại...');
            Con_device([], []);
        else
            last_error = "Lỗi khi đọc dữ liệu PWM: " + err.message;
            fprintf('%.3f - Debug: %s\n', toc, last_error);
        end
        return;
    end

    % Khởi tạo pwm_data_buffer nếu rỗng
    if isempty(pwm_data_buffer)
        pwm_data_buffer = uint8([]);
    end

    % Nối dữ liệu mới vào bộ đệm
    try
        pwm_data_buffer = [pwm_data_buffer, new_data]; %#ok<AGROW>
        fprintf('%.3f - Debug: Kích thước bộ đệm PWM %d byte\n', toc, length(pwm_data_buffer));
    catch err
        last_error = "Lỗi khi nối dữ liệu vào bộ đệm: " + err.message;
        fprintf('%.3f - Debug: %s\n', toc, last_error);
        return;
    end

    % Xử lý các gói PWM hoàn chỉnh (9 byte)
    PWM_PACKET_SIZE = 9;
    while length(pwm_data_buffer) >= PWM_PACKET_SIZE
        % Lấy gói dữ liệu
        data = pwm_data_buffer(1:PWM_PACKET_SIZE);
        fprintf('%.3f - Debug: Xử lý gói PWM: %s\n', toc, mat2str(data));

        % Kiểm tra định dạng gói (0x01 cho PWM)
        if data(1) == 0x01
            % Trích xuất total_pwm1 (4 byte, little-endian)
            pwm_bytes1 = uint8(data(2:5));
            pwm_total1 = double(typecast(pwm_bytes1, 'uint32'));
            % Trích xuất total_pwm2 (4 byte, little-endian)
            pwm_bytes2 = uint8(data(6:9));
            pwm_total2 = double(typecast(pwm_bytes2, 'uint32'));
            fprintf('%.3f - Debug: PWM1=%d, PWM2=%d\n', toc, pwm_total1, pwm_total2);
        else
            fprintf('%.3f - Debug: Gói PWM không hợp lệ, identifier: %d\n', toc, data(1));
        end
        
        % Loại bỏ gói đã xử lý khỏi bộ đệm
        pwm_data_buffer = pwm_data_buffer(PWM_PACKET_SIZE+1:end);
        fprintf('%.3f - Debug: Kích thước bộ đệm PWM sau xử lý %d byte\n', toc, length(pwm_data_buffer));
    end
end


%% ================== CẬP NHẬT PLOT ==================

function update_plot()
    global obj angles distances lidar_state;

    if lidar_state ~= 1 || isempty(angles) || ~isvalid(obj.ax)
        return;
    end

    % Chỉ giữ 855 điểm cuối để vẽ cho rõ
    num_show = 855;
    if length(angles) > num_show
        angles    = angles(end-num_show+1:end);
        distances = distances(end-num_show+1:end);
    end

    cla(obj.ax);
    polarplot(obj.ax, deg2rad(angles), distances, '.b');
    drawnow;
end
