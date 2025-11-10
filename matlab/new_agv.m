clear
clc
% Global variable-----------------------------------------------------------
x = 1000;
y = 500;
global NUM_LIDAR_POINTS;
global DATA_PACKET_SIZE;
% Filter
global delta_angle;
global distance_threshold;
delta_angle = 360 / 1000;
distance_threshold = 6000;
NUM_LIDAR_POINTS = 55;
DATA_PACKET_SIZE = 220;

global obj;
global connector;
global lidar_state;
global HC12_state
global angles;
global distances;
global timestamps;
global h_plot_all; % Đối tượng polarplot cho tất cả điểm
global h_plot_current; % Đối tượng polarplot cho điểm hiện tại
global last_error; % Lưu lỗi gần nhất (debug ẩn)
global point_count; % Lưu số điểm (debug ẩn)
global alpha_values;

connector = struct('a',[],'c',[]);
lidar_state = 0;
HC12_state = 0;
angles = []; % Lưu trữ góc (độ)
distances = []; % Lưu trữ khoảng cách (milimet)
timestamps = []; % Lưu trữ thời gian của điểm (giây)
h_plot_all = [];
h_plot_current = [];
alpha_values = [];
last_error = "";
point_count = 0;

global manual_command_sent;
manual_command_sent = false;  % Ban đầu chưa gửi

global key;
key = struct("up",0,"down",0,"left",0,"right",0);

obj = struct('figure',[],...
    'BLE_list',[],'Connect',[],'Disconnect',[],'Scan',[],...
    'd_joint',[],'a_joint',[],...
    'Roll',[],'Pitch',[],'Yaw',[],...
    'Auto_list',[],'Run',[],'Pause',[],'Stop',[],...
    'dir',[],'speed',[],'angle',[],'distance',[]);
obj.a_value = zeros(1,NUM_LIDAR_POINTS);
obj.d_value = zeros(1,NUM_LIDAR_POINTS); 

%% -------------- GUI ---------------- %%
obj.figure = uifigure('Position', [500 200 360 410],'KeyReleaseFcn', @keyReleaseCallback,'KeyPressFcn',@keyPressCallback);

% Graph creating------------------------------------------------------------
obj.BLE_list = uidropdown(obj.figure,'Position',[18 40 100 22],'Items',{});
obj.HC12_Connect = uibutton(obj.figure, ...
    'Position', [274 130 70 22], ...
    'Text', 'HC12', ...
    'ButtonPushedFcn', @Con_HC12);
obj.Scan = uibutton(obj.figure,'Position',[126 40 70 22],'Text','Scan','ButtonPushedFcn',@Scan_device);
obj.Connect = uibutton(obj.figure,'Position',[200 40 70 22],'Text','Lidar','ButtonPushedFcn',@Con_device);
obj.Disconnect = uibutton(obj.figure,'Position',[274 40 70 22],'Text','Disconnect','ButtonPushedFcn',@Dis_device);
obj.Mode_list = uidropdown(obj.figure,'Position',[18 10 100 22],'Items',{'Manual';'Simple drive';'Auto Drive'});
obj.Run = uibutton(obj.figure,'Position',[126 10 70 22],'Text','Run','ButtonPushedFcn',@Run_device,'Interruptible','on');
obj.Pause = uibutton(obj.figure,'state','Position',[200 10 70 22],'Text','Pause','Enable','off','ValueChangedFcn',@Pause_device);
obj.Stop = uibutton(obj.figure,'Position',[274 10 70 22],'Text','Stop','Enable','off','ButtonPushedFcn',@Stop_device);
obj.dir = uieditfield(obj.figure,'numeric','Position',[92 70 70 22]);
obj.speed = uieditfield(obj.figure,'numeric','Position',[92 100 70 22]);
dir = uilabel(obj.figure,'Text','Direction:','Position',[18 70 70 22]);
speed = uilabel(obj.figure,'Text','Speed:','Position',[18 100 70 22]);
obj.angle = uieditfield(obj.figure,'numeric','Position',[274 70 70 22]);
obj.distance = uieditfield(obj.figure,'numeric','Position',[274 100 70 22]);
angle = uilabel(obj.figure,'Text','Angle:','Position',[200 70 70 22]);
distance = uilabel(obj.figure,'Text','Distance:','Position',[200 100 70 22]);
obj.ax = polaraxes(obj.figure);
obj.ax.Units = 'pixels';
obj.ax.RLim = [0, 5000];
obj.ax.ThetaDir = 'clockwise'; % Góc tăng ngược chiều kim đồng hồ
obj.ax.ThetaZeroLocation = 'right'; % Góc 0° ở trục y dương
obj.ax.Position = [45, 150, 282, 234];
title(obj.ax, 'Robot Polar Map');

% Callback functions--------------------------------------------------------
function Scan_device(src, event)
    global obj;
    list = blelist;
    for i = 1:size(list,1)
        if strcmp(list.Name(i),"Quadrup")
            obj.BLE_list.Items = "Quadrup";
            obj.BLE_list.Value = "Quadrup";
            break;
        end
    end
end

function Con_HC12(src, event)
    global connector;
    global obj;
    global last_error;
    global HC12_state;

    % Nếu chưa có trạng thái thì khởi tạo
    if isempty(HC12_state)
        HC12_state = 0;
    end

    try
        if HC12_state == 0

            if isfield(connector, 'hc12') && ~isempty(connector.hc12) && isvalid(connector.hc12)
    try
        disp('Closing previous HC12 connection...');
        delete(connector.hc12);
        clear connector.hc12;  % hoặc 
        pause(0.5); % đợi MATLAB giải phóng cổng
    catch
        disp('Warning: Failed to clear previous HC12 connection.');
    end
end
            % === Kết nối HC-12 ===
            port = "COM5";     % Cập nhật theo cổng thật của bạn
            baud = 9600;
            connector.hc12 = serialport(port, baud);

            configureTerminator(connector.hc12, "LF");
            flush(connector.hc12);
            disp("HC-12 connected successfully");

            obj.Run.Enable = 'on';
            HC12_state = 1;
            src.Text = 'Disconnect';   % đổi chữ nút
            last_error = "";

        else
            % === Ngắt kết nối HC-12 ===
            if isfield(connector, 'hc12') && isvalid(connector.hc12)
                clear connector.hc12;
                disp("HC-12 disconnected");
            end

            obj.Run.Enable = 'off';
            HC12_state = 0;
            src.Text = 'HC12';   % đổi chữ nút về lại ban đầu
        end

    catch err
        last_error = "Error in HC12 toggle: " + err.message;
        disp(last_error);
        HC12_state = 0;
        src.Text = 'HC12';
    end
end



function Con_device(src, event)
    global obj;
    global connector;
    global lidar_state;
    global angles;
    global distances;
    global timestamps;
    global h_plot_all;
    global h_plot_current;
    global last_error;
    
    % Ngắt kết nối hiện tại nếu tồn tại
    if ~isempty(connector.a)
        connector.a = [];
        connector.c = [];
        disp("Previous BLE connection disconnected");
    end
    try
        connector.a = ble(obj.BLE_list.Value);
        connector.c = characteristic(connector.a, "a15b89c6-1042-4c05-af06-52bb41e51c1e", "a15b89c6-1042-4c05-af06-52bb41e51c1e");
        subscribe(connector.c); % Kích hoạt notification
        disp("BLE Connected, notification subscribed");
        % Kích hoạt nút Run và reset trạng thái
        obj.Run.Enable = 'on';
        obj.Pause.Enable = 'off';
        obj.Pause.Value = 0;
        obj.Stop.Enable = 'off';
        lidar_state = 0;
        angles = [];
        distances = [];
        timestamps = [];
        h_plot_all = [];
        h_plot_current = [];
        last_error = "";
    catch err
        connector.a = [];
        connector.c = [];
        last_error = "Error connecting BLE: " + err.message;
        disp(last_error);
    end
end


function Dis_device(src, event)
    global connector;
    global angles;
    global distances;
    global timestamps;
    global obj;
    global lidar_state;
    global h_plot_all;
    global h_plot_current;
    global last_error;
    if ~isempty(connector.a)
        connector.a = [];
        connector.c = [];
        disp("BLE Disconnected");
    end
    % Reset trạng thái GUI và biểu đồ
    obj.Run.Enable = 'on';
    obj.Pause.Enable = 'off';
    obj.Pause.Value = 0;
    obj.Stop.Enable = 'off';
    lidar_state = 0;
    angles = [];
    distances = [];
    timestamps = [];
    h_plot_all = [];
    h_plot_current = [];
    last_error = "";
    cla(obj.ax); % Xóa biểu đồ
end

function Run_device(src, event)
    global lidar_state;
    global obj;
    global manual_command_sent;
    lidar_state = 1;
    obj.Run.Enable = 'off';
    obj.Pause.Enable = 'on';
    obj.Stop.Enable = 'on';
    action();
end

function Pause_device(src, event)
    global lidar_state;
    global obj;
    if lidar_state == 1 || lidar_state == 2
        if obj.Pause.Value == 1
            lidar_state = 2;
        else
            lidar_state = 1;
        end
    end
end

function Stop_device(src, event)
    global lidar_state;
    global obj;
    global angles;
    global distances;
    global timestamps;
    global h_plot_all;
    global h_plot_current;
    global last_error;
    global manual_command_sent;
    manual_command_sent = false;
    lidar_state = 0;
    obj.Run.Enable = 'on';
    obj.Pause.Enable = 'off';
    obj.Pause.Value = 0;
    obj.Stop.Enable = 'off';
    angles = [];
    distances = [];
    timestamps = [];
    h_plot_all = [];
    h_plot_current = [];
    last_error = "";
    cla(obj.ax); % Xóa biểu đồ
end



function keyPressCallback(src, event)
    global lidar_state;
    global key;
    if lidar_state == 1
        switch event.Key
            case "w"
                key.up = 1;
            case "s"
                key.down = 1;
            case "a"
                key.left = 1;
            case "d"
                key.right = 1;
        end
    end
    %disp(key)
end

function keyReleaseCallback(src, event)
    global lidar_state;
    global key;
    if lidar_state == 1
        switch event.Key
            case "w"
                key.up = 0;
            case "s"
                key.down = 0;
            case "a"
                key.left = 0;
            case "d"
                key.right = 0;
        end
    end
    %disp(key)
end

% Support functions---------------------------------------------------------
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





% Add this global variable for buffering
global data_buffer;
data_buffer = uint8([]);

% Modify the read_data function
function read_data()
    global NUM_LIDAR_POINTS;
    global DATA_PACKET_SIZE;
    global delta_angle;
    global distance_threshold;
    global connector;
    global obj;
    global angles;
    global distances;
    global timestamps;
    global point_count;
    global last_error;
    global alpha_values;
    global data_buffer; 



    % Kiểm tra kết nối BLE
    if isempty(connector.c) || ~isvalid(connector.c)
        last_error = "Lỗi: Đặc tính BLE rỗng hoặc không hợp lệ";
        fprintf('%.3f - Debug: %s\n', toc, last_error);
        return;
    end

    % Đọc dữ liệu từ BLE
    try
        new_data = read(connector.c); % Đọc dữ liệu dưới dạng uint8
        if isempty(new_data)
            % fprintf('%.3f - Debug: Không nhận được dữ liệu\n', toc);
            return;
        end
        % Đảm bảo new_data là vector hàng
        new_data = uint8(new_data(:)'); % Chuyển thành vector hàng
        % fprintf('%.3f - Debug: Nhận được %d byte, kích thước: %s\n', toc, length(new_data), mat2str(size(new_data)));
    catch err
        if contains(err.message, 'disconnected')
            disp('BLE đã ngắt kết nối, đang thử kết nối lại...');
            Con_device([], []);
        else
            last_error = "Lỗi khi đọc dữ liệu BLE: " + err.message;
            % fprintf('%.3f - Debug: %s\n', toc, last_error);
        end
        return;
    end

    % Khởi tạo data_buffer nếu rỗng
    if isempty(data_buffer)
        data_buffer = uint8([]);
    end

    % Nối dữ liệu mới vào bộ đệm
    try
        data_buffer = [data_buffer, new_data]; % Nối vector hàng
        % fprintf('%.3f - Debug: Kích thước bộ đệm hiện tại %d byte\n', toc, length(data_buffer));
    catch err
        last_error = "Lỗi khi nối dữ liệu vào bộ đệm: " + err.message;
        % fprintf('%.3f - Debug: %s\n', toc, last_error);
        return;
    end

    % Xử lý các gói dữ liệu hoàn chỉnh từ bộ đệm
    while length(data_buffer) >= DATA_PACKET_SIZE
        % Lấy gói dữ liệu (220 byte cho 55 điểm)
        data = data_buffer(1:DATA_PACKET_SIZE);

        % Xử lý gói dữ liệu
        max_points = 1500;
        valid_points = 0;
        for i = 0:(NUM_LIDAR_POINTS - 1)
            angle_bytes = uint8(data(1+i*4:2+i*4)); % 2 byte cho góc
            distance_bytes = uint8(data(3+i*4:4+i*4)); % 2 byte cho khoảng cách
            obj.a_value(i+1) = double(typecast(angle_bytes, 'uint16')) / 10;
            obj.d_value(i+1) = double(typecast(distance_bytes, 'uint16'));
            % fprintf('%.3f - Debug: Điểm %d, góc=%.1f, khoảng cách=%.1f\n', toc, i+1, obj.a_value(i+1), obj.d_value(i+1));
            
            % --- Lọc và thêm điểm hợp lệ với delta_angle ---
            if obj.a_value(i+1) >= 0 && obj.a_value(i+1) <= 360 && obj.d_value(i+1) > 0 && obj.d_value(i+1) <= distance_threshold
            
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
                    if (obj.a_value(i+1) - angles(end)) >= 0.3 && (obj.a_value(i+1) - angles(end)) <= 0.4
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

        
       % fprintf('%.3f - Debug: Đã xử lý %d điểm hợp lệ\n', toc, valid_points);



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
        % fprintf('%.3f - Debug: Tổng số điểm trong bộ đệm: %d\n', toc, length(angles));
        
        % --- In toàn bộ dữ liệu khi đủ 1000 điểm và gọi Python ---
        if length(angles) >= 1000
            [angles, sort_idx] = sort(angles);             % angles được sắp xếp tăng dần
            distances   = distances(sort_idx);             % sắp xếp tương ứng
            timestamps  = timestamps(sort_idx);
            alpha_values = alpha_values(sort_idx);
            data = [angles, distances];
            fprintf('%.3f - LIDAR đủ 1000 điểm:\n', toc);
            disp(table((1:length(angles))', angles, distances, ...
                'VariableNames', {'Index', 'Angle_deg', 'Distance_mm'}));
            
            % -- BẮT ĐẦU GHI FILE DỮ LIỆU --
            try
                % Xác định thư mục project (thư mục cha của thư mục chứa file này)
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
                writematrix(data, fname, 'Delimiter', '\t');
                fprintf('%.3f - Saved LIDAR data to %s\n', toc, fname);
            catch err
                fprintf('%.3f - Error saving LIDAR data: %s\n', toc, err.message);
            end
            % -- KẾT THÚC GHI FILE DỮ LIỆU --
            
            % -- BẮT ĐẦU GỌI PYTHON ĐỂ XỬ LÝ --
            try
                result = pyrunfile("algorithms/main.py", "result", "data", double(data));
                % Truy cập kết quả
                seed_segments = result{'seed_segments'};  % Python list -> MATLAB cell array
                line_segments = result{'line_segments'};  % Python list -> MATLAB cell array
                line_endpoints = double(result{'line_endpoints'});  % numpy array -> MATLAB matrix
                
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
                angles = [];
                distances = [];
            catch err
                fprintf('%.3f - Error calling Python: %s\n', toc, err.message);
            end
            % -- KẾT THÚC GỌI PYTHON --
        end

        
        % Loại bỏ gói đã xử lý khỏi bộ đệm
        data_buffer = data_buffer(DATA_PACKET_SIZE+1:end);
        %fprintf('%.3f - Debug: Đã xử lý gói, kích thước bộ đệm hiện tại %d\n', toc, length(data_buffer));
    end
end

function send_data(distance, direction, v, w)
    global connector;
    global last_error;

    try
        if isfield(connector, 'hc12') && ~isempty(connector.hc12) && isvalid(connector.hc12)
            % === GIỚI HẠN GIÁ TRỊ ===
            v = max(min(v, 100.0), -100.0);
            w = max(min(w, 100.0), -100.0);
            distance = max(min(distance, 65535), 0);
            direction = max(min(direction, 65535), 0);

            % === CHUYỂN SANG BYTE ===
            dist_bytes = typecast(uint16(round(distance)), 'uint8');   % uint16 => 2 byte
            dir_bytes  = typecast(uint16(round(direction)), 'uint8');  % uint16 => 2 byte
            
            v_int = int16(round(v * 10));   
            w_int = int16(round(w * 10));

            v_bytes = typecast(v_int, 'uint8');  % 2 byte, little-endian
            w_bytes = typecast(w_int, 'uint8');  % 2 byte

            % === TẠO GÓI 10 BYTE ===
            % [0xAA] [dist:2] [dir:2] [w:2] [v:2] [0x55]
            val = uint8([ ...
                170, ...           % 0xAA
                dist_bytes, ...    % distance (2)
                dir_bytes,  ...    % direction (2)
                w_bytes,    ...    % w * 10 (2)
                v_bytes,    ...    % v * 10 (2)
                85 ...             % 0x55
            ]);

            % === GỬI ===
            write(connector.hc12, val, "uint8");
            fprintf('Sent packet: [AA %02X %02X %02X %02X %02X %02X %02X %02X 55] | distance=%d, direction=%d, v=%.2f, w=%.2f\n', ...
                val(2), val(3), val(4), val(5), val(6), val(7), val(8), val(9), distance, direction, v, w);

        else
            last_error = "Error: HC12 not connected or invalid";
            disp(last_error);
        end
    catch err
        last_error = "Error sending via HC12: " + err.message;
        disp(last_error);
    end
end


function val = float_convert(byte)
    b = uint8([byte(1),byte(2),byte(3),byte(4)]);
    val = typecast(b, 'single');
    
end

function val = int_convert(byte)
    b = uint8([byte(1),byte(2)]);
    val = typecast(b, 'int16');
end

% Manual--------------------------------------------------------------------
function Manual()
    global NUM_LIDAR_POINTS;
    global DATA_PACKET_SIZE;
    global obj;
    global lidar_state;
    global HC12_state;
    global angles;
    global distances;
    global timestamps;
    global h_plot_all;
    global h_plot_current;
    global point_count;
    global alpha_values;
    global manual_command_sent;
    fprintf('%.3f - Debug: Entered Manual mode\n', toc);
    obj.Pause.Enable = 'off';
    hold(obj.ax, "on");
    obj.ax.RLim = [0, 5000];
    obj.ax.ThetaDir = 'clockwise';
    obj.ax.ThetaZeroLocation = 'right';
    if ~isvalid(obj.ax)
        fprintf('%.3f - Error: Polar axes invalid, recreating\n', toc);
        obj.ax = polaraxes(obj.figure);
        obj.ax.Units = 'pixels';
        obj.ax.RLim = [0, 5000];
        obj.ax.ThetaDir = 'clockwise';
        obj.ax.ThetaZeroLocation = 'right';
        obj.ax.Position = [45, 150, 282, 234];
        title(obj.ax, 'Robot Polar Map');
    end
    if isempty(h_plot_all) || ~isvalid(h_plot_all)
        h_plot_all = polarscatter(obj.ax, 0, 0, 6, 'b', 'Marker', 'o', 'LineWidth', 1);
        set(h_plot_all, 'AlphaData', 0.1);
    end
    if isempty(h_plot_current) || ~isvalid(h_plot_current)
        h_plot_current = polarscatter(obj.ax, 0, 0, 10, 'r', 'Marker', 'o', 'MarkerFaceColor', 'r');
        set(h_plot_current, 'AlphaData', 1.0);
    end

    if manual_command_sent
        disp('Manual: Lệnh đã được gửi trước đó!');
        return;
    end

    % take value
    target_direction = obj.dir.Value;
    target_distance = obj.distance.Value;

    if isnan(target_direction) || isnan(target_distance) || target_distance <= 0
        disp('Manual: Vui lòng nhập Direction và Distance hợp lệ!');
        return;
    end

    % Calculate distance and direction
    v = obj.speed.Value;  % Tốc độ đi thẳng (có thể điều chỉnh)
    w = obj.angle.Value;

    send_data(target_distance, target_direction, v, w);
    % fprintf('Manual: sent v=%.1f, w=%.1f (direction=%.0f°, dist=%.0fmm)\n', ...
    %     v, w, target_direction, target_distance);

    % === ĐÁNH DẤU ĐÃ GỬI ===
    manual_command_sent = true;

    % === KÍCH HOẠT LIÊN TỤC ĐỌC LIDAR (nếu cần) ===
    while lidar_state == 1
        read_data();
        update_plot();
        figure(obj.figure);
        pause(0.1);
    end

    obj.Pause.Enable = 'on';
    hold(obj.ax, "off");
end

function simple_drive()
    global NUM_LIDAR_POINTS;
    global DATA_PACKET_SIZE;
    global obj;
    global lidar_state;
    global HC12_state;
    global key;
    global angles;
    global distances;
    global timestamps;
    global h_plot_all;
    global h_plot_current;
    global point_count;
    global alpha_values;

    obj.Pause.Enable = 'off';
    hold(obj.ax, "on");
    obj.ax.RLim = [0, 5000];
    obj.ax.ThetaDir = 'clockwise';
    obj.ax.ThetaZeroLocation = 'right';

    if isempty(h_plot_all) || ~isvalid(h_plot_all)
        h_plot_all = polarscatter(obj.ax, 0, 0, 6, 'b', 'Marker', 'o', 'LineWidth', 1);
        set(h_plot_all, 'AlphaData', 0.1);
    end
    if isempty(h_plot_current) || ~isvalid(h_plot_current)
        h_plot_current = polarscatter(obj.ax, 0, 0, 10, 'r', 'Marker', 'o', 'MarkerFaceColor', 'r');
        set(h_plot_current, 'AlphaData', 1.0);
    end

    while lidar_state == 1 || HC12_state == 1
        % Read LIDAR data if enabled
        if lidar_state == 1
            read_data();
            update_plot();
        end

        % Send control data if HC12 is connected
        if HC12_state == 1
            v = (key.up - key.down) * obj.speed.Value;
            w = (key.right - key.left) * obj.angle.Value;
            if v ~= 0 || w ~= 0
                send_data(0, 0, v, w);
            end
        end

        figure(obj.figure);
        drawnow;
        pause(0.1); % 100ms loop delay
    end

    key = struct('up', 0, 'down', 0, 'left', 0, 'right', 0);
    obj.Pause.Enable = 'on';
    hold(obj.ax, "off");
end

function autoDrive()
    global lidar_state;
    %Do some setup
    while lidar_state == 1
        fprintf('%.3f - Debug: Entered Auto Drive\n', toc);
        pwm_read();
        pause(0.1);
    end
end

function str = struct2str(s)
    fields = fieldnames(s);
    str = '';
    for i = 1:length(fields)
        str = sprintf('%s%s: %d', str, fields{i}, s.(fields{i}));
        if i < length(fields)
            str = sprintf('%s, ', str);
        end
    end
end

% Global variables for PWM data buffering
global pwm_data_buffer;
global pwm_total1;
global pwm_total2;
pwm_data_buffer = uint8([]);
pwm_total1 = 0;
pwm_total2 = 0;

function pwm_read()
    global connector;
    global pwm_data_buffer;
    global pwm_total1;
    global pwm_total2;
    global last_error;

    % Kiểm tra kết nối BLE
    if isempty(connector.c) || ~isvalid(connector.c)
        %last_error = "Lỗi: Đặc tính BLE rỗng hoặc không hợp lệ";
        %fprintf('%.3f - Debug: %s\n', toc, last_error);
        return;
    end

    % Đọc dữ liệu từ BLE
    try
        new_data = read(connector.c); % Đọc dữ liệu dưới dạng uint8
        if isempty(new_data)
            fprintf('%.3f - Debug: Không nhận được dữ liệu PWM\n', toc);
            return;
        end
        new_data = uint8(new_data(:)'); % Đảm bảo new_data là vector hàng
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
        pwm_data_buffer = [pwm_data_buffer, new_data];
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

function update_plot(~, ~)
    global obj;
    global angles;
    global distances;
    global h_plot_all;
    global lidar_state;

    if lidar_state ~= 1 || isempty(angles) || ~isvalid(obj.ax)
        return;
    end

    %read_data(); % đọc thêm điểm mới

    % Giữ lại 1000 điểm cuối
    num_show = 1000;
    if length(angles) > num_show
        angles = angles(end-num_show+1:end);
        distances = distances(end-num_show+1:end);
    end

    % Xóa toàn bộ và vẽ lại
    cla(obj.ax);
    polarplot(obj.ax, deg2rad(angles), distances, '.b');
    drawnow;
end
