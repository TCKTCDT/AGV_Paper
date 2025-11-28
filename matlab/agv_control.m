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
global mode_state HC12_state;
global angles distances qualities timestamps;
global h_plot_all h_plot_current;
global last_error point_count;
global alpha_values;
global data_buffer;
global manual_command_sent;
global key;
global pwm_data_buffer pwm_total1 pwm_total2;
global lidar_plot_on lidar_loop_running;
global frame_data frame_angles frame_distances frame_count;
global scan_file_counter last_angle frame_qualities;
lidar_plot_on      = false;
lidar_loop_running = false;
LIDAR_POINT_SIZE   = 7;
LIDAR_MAX_DISTANCE = 7000;     % mm
MAX_STORED_POINTS  = 1500;     % số điểm tối đa lưu để vẽ

% Biến mới cho việc thu thập 850 điểm/frame
frame_data         = [];       % Dữ liệu frame hiện tại [angle, distance]
frame_angles       = [];       % Góc của frame hiện tại
frame_distances    = [];       % Khoảng cách của frame hiện tại
frame_qualities    = [];       % Quality của frame hiện tại
frame_count        = 0;        % Số điểm hiện tại trong frame
scan_file_counter  = 1;        % Bộ đếm file scan
last_angle         = -999;     % Góc cuối cùng được thêm vào

% Trạng thái & dữ liệu
connector          = struct('a',[],'c',[],'hc12',[]);
mode_state        = 0;        % 0: dừng, 1: chạy, 2: tạm dừng (nếu dùng)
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
    'Text',            'LidarRun', ...
    'Enable',          'off', ...
    'ValueChangedFcn', @LidarRun_toggle);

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
    global obj connector mode_state;
    global angles distances qualities timestamps;
    global h_plot_all h_plot_current;
    global last_error data_buffer;
    global frame_data frame_angles frame_distances frame_count last_angle frame_qualities;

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
        obj.Pause.Enable = 'on';    % LidarRun dùng được sau khi connect
        obj.Pause.Value  = 0;
        obj.Pause.Text   = 'LidarRun';
        obj.Stop.Enable  = 'off';

        mode_state      = 0;
        angles           = [];
        distances        = [];
        qualities        = [];
        timestamps       = [];
        h_plot_all       = [];
        h_plot_current   = [];
        data_buffer      = uint8([]);
        last_error       = "";
        
        % Reset frame variables
        frame_data       = [];
        frame_angles     = [];
        frame_distances  = [];
        frame_qualities  = [];
        frame_count      = 0;
        last_angle       = -999;

    catch err
        connector.a = [];
        connector.c = [];
        last_error  = "Lỗi kết nối BLE: " + err.message;
        disp(last_error);
    end
end

function Dis_device(~, ~)
    % Ngắt BLE & reset dữ liệu LIDAR
    global connector obj mode_state;
    global angles distances qualities timestamps;
    global h_plot_all h_plot_current;
    global last_error data_buffer;
    global frame_data frame_angles frame_distances frame_count last_angle frame_qualities;

    if ~isempty(connector.a)
        connector.a = [];
        connector.c = [];
        disp("BLE disconnected.");
    end

    mode_state      = 0;
    angles           = [];
    distances        = [];
    qualities        = [];
    timestamps       = [];
    h_plot_all       = [];
    h_plot_current   = [];
    data_buffer      = uint8([]);
    last_error       = "";
    
    % Reset frame variables
    frame_data       = [];
    frame_angles     = [];
    frame_distances  = [];
    frame_qualities  = [];
    frame_count      = 0;
    last_angle       = -999;

    obj.Run.Enable   = 'on';
    obj.Pause.Enable = 'off';   % không dùng khi chưa connect
    obj.Pause.Value  = 0;
    obj.Pause.Text   = 'LidarRun';
    obj.Stop.Enable  = 'off';

    cla(obj.ax);
end

function Run_device(~, ~)
    % Bấm Run: bật chế độ đang chọn
    global mode_state obj manual_command_sent;
    mode_state         = 1;
    manual_command_sent = false;

    obj.Run.Enable   = 'off';
    obj.Stop.Enable  = 'on';

    action();
end

function Pause_device(~, ~)
    % Pause/Resume nếu bạn muốn dùng trạng thái 2
    global mode_state obj;
    if mode_state == 1 || mode_state == 2
        if obj.Pause.Value
            mode_state = 2;
        else
            mode_state = 1;
        end
    end
end

function Stop_device(~, ~)
    % Dừng hẳn, reset mọi thứ
    global mode_state obj;
    global angles distances qualities timestamps;
    global h_plot_all h_plot_current;
    global last_error data_buffer manual_command_sent;
    global frame_data frame_angles frame_distances frame_count last_angle frame_qualities;

    mode_state         = 0;
    manual_command_sent = false;

    angles           = [];
    distances        = [];
    qualities        = [];
    timestamps       = [];
    h_plot_all       = [];
    h_plot_current   = [];
    data_buffer      = uint8([]);
    last_error       = "";
    
    % Reset frame variables
    frame_data       = [];
    frame_angles     = [];
    frame_distances  = [];
    frame_qualities  = [];
    frame_count      = 0;
    last_angle       = -999;

    obj.Run.Enable   = 'on';
obj.Pause.Enable = 'on';      % vẫn cho phép bật/tắt LidarRun
obj.Pause.Value  = 0;
obj.Pause.Text   = 'LidarRun';
obj.Stop.Enable  = 'off';


    cla(obj.ax);
end

function keyPressCallback(~, event)
    % Bàn phím W/A/S/D cho Simple drive
    global mode_state key;
    if mode_state == 1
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
    global mode_state key;
    if mode_state == 1
        switch event.Key
            case 'w', key.up    = 0;
            case 's', key.down  = 0;
            case 'a', key.left  = 0;
            case 'd', key.right = 0;
        end
    end
end

function LidarRun_toggle(src, ~)
    global lidar_plot_on lidar_loop_running obj;

    if src.Value
        % Bật Lidar plot
        lidar_plot_on = true;
        src.Text = 'LidarStop';

        
        % if ~strcmp(obj.Mode_list.Value, 'Manual')
        %     disp("LidarRun hiện mới cấu hình cho Manual mode.");
        %     src.Value = false;
        %     lidar_plot_on = false;
        %     src.Text = 'LidarRun';
        %     return;
        % end

        % Nếu chưa có vòng update đang chạy thì start
        if ~lidar_loop_running
            lidar_loop_running = true;
            background_lidar_update();   % vòng while sẽ chạy ở đây
        end
    else
        % Tắt Lidar plot
        lidar_plot_on = false;
        src.Text = 'LidarRun';
        % background_lidar_update sẽ tự thoát và set lại lidar_loop_running = false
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


%% ================== ĐỌC DỮ LIỆU LIDAR (5 BYTE / POINT) ==================

function read_data()
    global connector data_buffer;
    global angles distances qualities timestamps alpha_values;
    global last_error point_count;
    global LIDAR_POINT_SIZE LIDAR_MAX_DISTANCE MAX_STORED_POINTS;
    global frame_data frame_angles frame_distances frame_count;
    global scan_file_counter last_angle;
    global frame_qualities;

    % Cấu hình thu thập frame
    POINTS_PER_FRAME = 850;      % Số điểm mỗi frame
    MIN_ANGLE_DELTA = 0.3;       % Góc tối thiểu giữa các điểm (độ)
    MIN_QUALITY = 15;

    % Không có characteristic BLE hợp lệ -> thoát
    if isempty(connector.c) || ~isvalid(connector.c)
        return;
    end

    % Đọc block mới
    try
        new_data = read(connector.c);         % uint8
        if isempty(new_data)
            return;
        end
        new_data = uint8(new_data(:)');       % đảm bảo vector hàng
    catch err
        if contains(err.message, 'disconnected')
            disp('BLE bị ngắt, cần connect lại.');
        else
            last_error = "Lỗi đọc BLE: " + err.message;
            disp(last_error);
        end
        return;
    end

    % Ghép vào buffer stream
    data_buffer = [data_buffer, new_data]; %#ok<AGROW>

    HEADER        = uint8([170, 1]);   % 0xAA, 0x01
    MIN_FRAME_LEN = LIDAR_POINT_SIZE;  % = 7

    while length(data_buffer) >= MIN_FRAME_LEN
        % Tìm vị trí header [0xAA 0x01]
        idx = find( ...
            data_buffer(1:end-MIN_FRAME_LEN+1) == HEADER(1) & ...
            data_buffer(2:end-MIN_FRAME_LEN+2) == HEADER(2), ...
            1);

        if isempty(idx)
            % Không tìm thấy header: giữ lại tối đa 6 byte cuối để tránh cắt đôi header
            if length(data_buffer) > (MIN_FRAME_LEN-1)
                data_buffer = data_buffer(end-MIN_FRAME_LEN+2:end);
            end
            break;
        end

        % Chưa đủ 1 frame trọn vẹn sau header -> đợi thêm
        if length(data_buffer) < idx + MIN_FRAME_LEN - 1
            if idx > 1
                data_buffer = data_buffer(idx:end);
            end
            break;
        end

        % Lấy đúng 1 frame 7 byte: [0xAA][0x01][ang_L][ang_H][dist_L][dist_H][qual]
        frame = data_buffer(idx : idx + MIN_FRAME_LEN - 1);

        ang_raw  = uint16(frame(3)) + bitshift(uint16(frame(4)), 8);
        dist_raw = uint16(frame(5)) + bitshift(uint16(frame(6)), 8);
        q_raw    = double(frame(7));

        angle_deg = double(ang_raw) / 10.0;
        dist_mm   = double(dist_raw);
        quality = double(q_raw);

        % Điều kiện hợp lệ
        if angle_deg >= 0 && angle_deg <= 360 && ...
           dist_mm   > 0   && dist_mm <= LIDAR_MAX_DISTANCE

            % Kiểm tra điều kiện góc tối thiểu
            angle_ok = true;
            if last_angle ~= -999
                angle_diff = abs(angle_deg - last_angle);
                % Xử lý việc wrap around 0/360
                if angle_diff > 180
                    angle_diff = 360 - angle_diff;
                end
                if angle_diff < MIN_ANGLE_DELTA && quality >= MIN_QUALITY
                    angle_ok = false;
                end
            end
            
            % Thêm điểm nếu thỏa mãn điều kiện góc
            if angle_ok
                % Thêm vào frame hiện tại
                frame_angles = [frame_angles; angle_deg];      %#ok<AGROW>
                frame_distances = [frame_distances; dist_mm];  %#ok<AGROW>
                frame_qualities = [frame_qualities; q_raw];    %#ok<AGROW>
                frame_count = frame_count + 1;
                last_angle = angle_deg;
                
                % Thêm vào buffer để hiển thị
                angles      = [angles; angle_deg];  %#ok<AGROW>
                distances   = [distances; dist_mm]; %#ok<AGROW>
                qualities   = [qualities; q_raw];   %#ok<AGROW>
                timestamps  = [timestamps; now()];  %#ok<AGROW>
                alpha_values= [alpha_values; 1.0];  %#ok<AGROW>
                point_count = point_count + 1;
                
                % Kiểm tra nếu đủ 850 điểm
                if frame_count >= POINTS_PER_FRAME
                    save_and_process_frame();
                    % Reset frame
                    frame_angles = [];
                    frame_distances = [];
                    frame_qualities = [];
                    frame_count = 0;
                    last_angle = -999;
                end
            end
        end

        % Bỏ toàn bộ frame đã xử lý + phần trước nó
        data_buffer = data_buffer(idx + MIN_FRAME_LEN : end);
    end

    % Giới hạn số điểm hiển thị (buffer trượt)
    if length(angles) > MAX_STORED_POINTS
        idx = length(angles) - MAX_STORED_POINTS + 1;
        angles       = angles(idx:end);
        distances    = distances(idx:end);
        qualities    = qualities(idx:end);
        timestamps   = timestamps(idx:end);
        alpha_values = alpha_values(idx:end);
    end
end



%% ================== LƯU DỮ LIỆU VÀ CHẠY PYTHON ==================

function save_and_process_frame()
    global frame_angles frame_distances scan_file_counter;
    global frame_qualities;
    
    try
        % Tạo tên file
        filename = sprintf('lidar_scan_%d.txt', scan_file_counter);
        
        % Đường dẫn tuyệt đối đến thư mục data/real_data
        current_dir = fileparts(mfilename('fullpath'));
        project_root = fileparts(current_dir);  % Lên thư mục Full_Project
        data_dir = fullfile(project_root, 'data', 'real_data');
        filepath = fullfile(data_dir, filename);
        
        % Tạo thư mục nếu chưa tồn tại
        if ~exist(data_dir, 'dir')
            mkdir(data_dir);
        end
        
        % Lưu dữ liệu với format [angle distance]
        frame_data = [frame_angles, frame_distances, frame_qualities];
        
        % Ghi file với header và format 2 cột
        fid = fopen(filepath, 'w');
        if fid == -1
            fprintf('Loi: Khong the tao file %s\n', filepath);
            return;
        end
        
        % fprintf(fid, '%% LIDAR Scan Data - File %d\n', scan_file_counter);
        % fprintf(fid, '%% Format: [Angle(degrees) Distance(mm)]\n');
        % fprintf(fid, '%% Total points: %d\n', length(frame_angles));
        % fprintf(fid, '%% Timestamp: %s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
        
        for i = 1:length(frame_angles)
            fprintf(fid, '%.3f %.1f %.1f\n', frame_angles(i), frame_distances(i), frame_qualities(i));
        end
        
        fclose(fid);
        
        fprintf('✓ Da luu %d diem vao file: %s\n', length(frame_angles), filename);
        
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

        
        % Chạy Python script
        run_python_algorithm(project_root);
        
        % Tăng bộ đếm file
        scan_file_counter = scan_file_counter + 1;
        
    catch err
        fprintf('Loi khi luu du lieu: %s\n', err.message);
    end
end

function run_python_algorithm(project_root)
    try
        % Đường dẫn tới file Python
        python_file = fullfile(project_root, 'algorithms', 'main.py');
        
        % Kiểm tra file tồn tại
        if ~exist(python_file, 'file')
            fprintf('Canh bao: Khong tim thay file Python: %s\n', python_file);
            return;
        end
        
        % Chạy Python script bằng pyrunfile
        fprintf('-> Dang chay Python algorithm bang pyrunfile...\n');
        
        % Lưu thư mục hiện tại và chuyển tới project root
        old_dir = pwd;
        cd(project_root);
        
        try
            % Đơn giản: chỉ chạy pyrunfile mà không cấu hình pyenv
            pyrunfile(python_file);
            fprintf('✓ Python algorithm hoan thanh bang pyrunfile\n');
            
        catch py_err
            fprintf('Python algorithm co loi: %s\n', py_err.message);
            % Nếu có Python exception, in thêm thông tin
            if isprop(py_err, 'cause') && ~isempty(py_err.cause)
                fprintf('Python error details: %s\n', string(py_err.cause{1}));
            end
        end
        
        % Trở lại thư mục cũ
        cd(old_dir);
        
    catch err
        fprintf('Loi khi chay Python: %s\n', err.message);
        % Trở lại thư mục cũ trong trường hợp lỗi
        cd(old_dir);
    end
end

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
    global obj mode_state manual_command_sent;
    global h_plot_all h_plot_current;

    mode_state = 1;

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
    global obj mode_state HC12_state key;
    global h_plot_all h_plot_current;

    mode_state = 1;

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
    while mode_state == 1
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
    global mode_state;
    % Ở đây bạn có thể cài thuật toán tự hành:
    % đọc LIDAR, đọc PWM, ra quyết định...
    while mode_state == 1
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
    global obj angles distances frame_count;

    if isempty(angles) || ~isvalid(obj.ax)
        return;
    end

    % Chỉ giữ 400 điểm cuối để vẽ cho rõ
    num_show = 400;
    if length(angles) > num_show
        angles_plot    = angles(end-num_show+1:end);
        distances_plot = distances(end-num_show+1:end);
    else
        angles_plot    = angles;
        distances_plot = distances;
    end

    cla(obj.ax);
    polarplot(obj.ax, deg2rad(angles_plot), distances_plot, '.b');
    
    % Hiển thị thông tin frame hiện tại
    title(obj.ax, sprintf('Robot Polar Map - Frame: %d/850 points', frame_count));
end


%% ================== VÒNG LẶP CẬP NHẬT NỀN (MANUAL) ==================

function background_lidar_update()
    global lidar_plot_on lidar_loop_running;

    while lidar_plot_on
        read_data();
        update_plot();
        drawnow limitrate;
        pause(0.05);
    end

    lidar_loop_running = false;
end
