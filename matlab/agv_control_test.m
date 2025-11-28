clear;
clc;

%% ================== CẤU HÌNH & BIẾN TOÀN CỤC ==================

% Định dạng dữ liệu LIDAR gửi từ ESP32:
% Mỗi điểm: 5 byte = [angle_L][angle_H][dist_L][dist_H][quality]
%  - angle_raw / 10 = góc (độ), 0–360
%  - dist_raw       = khoảng cách (mm), 0–7000
%  - quality        = 0–20 (1 byte)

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
global delta_angle;
global distance_threshold;
delta_angle = 360 / 855;
distance_threshold = 6000;

LIDAR_POINT_SIZE   = 5;
LIDAR_MAX_DISTANCE = 7000;     % mm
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
            background_lidar_update();
        case 'Simple drive'
            simple_drive();
        case 'Auto Drive'
            autoDrive();
    end
end


%% ================== ĐỌC DỮ LIỆU LIDAR (5 BYTE / POINT) ==================

function read_data()
    global connector data_buffer;
    global angles distances qualities timestamps alpha_values;
    global last_error point_count;
    global LIDAR_POINT_SIZE LIDAR_MAX_DISTANCE MAX_STORED_POINTS;

    % Không có characteristic BLE hợp lệ -> thoát
    if isempty(connector.c) || ~isvalid(connector.c)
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
            disp('BLE bị ngắt, cần connect lại.');
        else
            last_error = "Lỗi đọc BLE: " + err.message;
            disp(last_error);
        end
        return;
    end

    % Ghép vào buffer
    data_buffer = [data_buffer, new_data]; %#ok<AGROW>

    % Parse từng point đầy đủ 5 byte
    while length(data_buffer) >= LIDAR_POINT_SIZE
        pkt = data_buffer(1:LIDAR_POINT_SIZE);

        ang_raw  = uint16(pkt(1)) + bitshift(uint16(pkt(2)), 8);
        dist_raw = uint16(pkt(3)) + bitshift(uint16(pkt(4)), 8);
        q_raw    = double(pkt(5));         % quality 0–20

        angle_deg = double(ang_raw) / 10.0;
        dist_mm   = double(dist_raw);

        % Điều kiện hợp lệ
        if angle_deg >= 0 && angle_deg <= 360 && dist_mm > 0 && dist_mm <= LIDAR_MAX_DISTANCE
                angles     = [angles; angle_deg];   %#ok<AGROW>
                distances  = [distances; dist_mm];  %#ok<AGROW>
                qualities  = [qualities; q_raw];    %#ok<AGROW>
                timestamps = [timestamps; now()];   %#ok<AGROW>
    
                alpha_values = [alpha_values; 1.0]; %#ok<AGROW>
                point_count  = point_count + 1;
        end

        % Bỏ 5 byte đã xử lý
        data_buffer = data_buffer(LIDAR_POINT_SIZE+1:end);
    end

    % Giới hạn số điểm (buffer trượt)
    if length(angles) > MAX_STORED_POINTS
        idx = length(angles) - MAX_STORED_POINTS + 1;
        angles       = angles(idx:end);
        distances    = distances(idx:end);
        qualities    = qualities(idx:end);
        timestamps   = timestamps(idx:end);
        alpha_values = alpha_values(idx:end);
    end
end


%% ================== GỬI LỆNH QUA HC-12 ==================

function send_data(distance, direction, v, w)
    global connector last_error;

    try
        if ~isfield(connector,'hc12') || isempty(connector.hc12) || ~isvalid(connector.hc12)
            last_error = "HC12 chưa kết nối";
            disp(last_error);
            return;
        end

        % Giới hạn
        v        = max(min(v, 100.0), -100.0);
        w        = max(min(w, 100.0), -100.0);
        distance = max(min(distance, 65535), 0);
        direction= max(min(direction, 65535), 0);

        dist_bytes = typecast(uint16(round(distance)), 'uint8');
        dir_bytes  = typecast(uint16(round(direction)), 'uint8');

        v_int   = int16(round(v * 10));
        w_int   = int16(round(w * 10));
        v_bytes = typecast(v_int, 'uint8');
        w_bytes = typecast(w_int, 'uint8');

        % Gói 10 byte: [0xAA][dist(2)][dir(2)][w(2)][v(2)][0x55]
        val = uint8([170, dist_bytes, dir_bytes, w_bytes, v_bytes, 85]);
        write(connector.hc12, val, "uint8");

    catch err
        last_error = "Lỗi gửi HC12: " + err.message;
        disp(last_error);
    end
end


%% ================== MANUAL MODE ==================

function Manual()
    global obj lidar_state manual_command_sent;
    global h_plot_all h_plot_current;

    lidar_state = 1;

    hold(obj.ax, "on");
    obj.ax.RLim              = [0, 5000];
    obj.ax.ThetaDir          = 'clockwise';
    obj.ax.ThetaZeroLocation = 'right';

    % Tạo scatter nếu chưa có
    if isempty(h_plot_all) || ~isvalid(h_plot_all)
        h_plot_all = polarscatter(obj.ax, 0, 0, 6, 'b', 'Marker','o','LineWidth',1);
        set(h_plot_all, 'AlphaData', 0.1);
    end
    if isempty(h_plot_current) || ~isvalid(h_plot_current)
        h_plot_current = polarscatter(obj.ax, 0, 0, 10, 'r', 'Marker','o','MarkerFaceColor','r');
        set(h_plot_current, 'AlphaData', 1.0);
    end

    % Chỉ cho phép gửi 1 lệnh cho mỗi lần Run (tránh spam)
    if manual_command_sent
        disp('Manual: Lệnh đã được gửi.');
        return;
    end

    target_direction = obj.dir.Value;
    target_distance  = obj.distance.Value;

    if isnan(target_direction) || isnan(target_distance) || target_distance <= 0
        disp('Manual: Nhập Direction & Distance hợp lệ.');
        return;
    end

    v = obj.speed.Value;  % tốc độ tiến
    w = obj.angle.Value;  % tốc độ quay

    send_data(target_distance, target_direction, v, w);
    manual_command_sent = true;
end


%% ================== SIMPLE DRIVE MODE ==================

function simple_drive()
    global obj lidar_state HC12_state key;
    global h_plot_all h_plot_current;

    lidar_state = 1;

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
    while lidar_state == 1
        read_data();
        update_plot();

        if HC12_state == 1
            v = (key.up   - key.down)  * obj.speed.Value;
            w = (key.right- key.left)  * obj.angle.Value;
            if v ~= 0 || w ~= 0
                send_data(0, 0, v, w);
            end
        end

        drawnow limitrate;
        pause(0.05);
    end

    % Reset phím sau khi thoát
    key = struct("up",0,"down",0,"left",0,"right",0);
    hold(obj.ax, "off");
end


%% ================== AUTO DRIVE MODE (KHUNG) ==================

function autoDrive()
    global lidar_state;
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
            return;
        end
        new_data = uint8(new_data(:)');
    catch err
        if contains(err.message, 'disconnected')
            disp('BLE ngắt kết nối khi đọc PWM.');
        else
            last_error = "Lỗi đọc PWM: " + err.message;
            disp(last_error);
        end
        return;
    end

    pwm_data_buffer = [pwm_data_buffer, new_data]; %#ok<AGROW>

    PWM_PACKET_SIZE = 9;
    while length(pwm_data_buffer) >= PWM_PACKET_SIZE
        data = pwm_data_buffer(1:PWM_PACKET_SIZE);

        if data(1) == 0x01
            pwm_total1 = double(typecast(uint8(data(2:5)), 'uint32'));
            pwm_total2 = double(typecast(uint8(data(6:9)), 'uint32'));
            fprintf('PWM1=%d, PWM2=%d\n', pwm_total1, pwm_total2);
        end

        pwm_data_buffer = pwm_data_buffer(PWM_PACKET_SIZE+1:end);
    end
end


%% ================== CẬP NHẬT PLOT ==================

function update_plot()
    global obj angles distances lidar_state;

    if lidar_state ~= 1 || isempty(angles) || ~isvalid(obj.ax)
        return;
    end

    % Chỉ giữ 400 điểm cuối để vẽ cho rõ
    num_show = 400;
    if length(angles) > num_show
        angles    = angles(end-num_show+1:end);
        distances = distances(end-num_show+1:end);
    end

    cla(obj.ax);
    polarplot(obj.ax, deg2rad(angles), distances, '.b');
end


%% ================== VÒNG LẶP CẬP NHẬT NỀN (MANUAL) ==================

function background_lidar_update()
    global lidar_state;
    while lidar_state == 1
        read_data();
        update_plot();
        drawnow limitrate;
        pause(0.05);
    end
end
