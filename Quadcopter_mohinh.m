% === 1. THAM SỐ CƠ BẢN VÀ MÔI TRƯỜNG ===
g = 9.81;       % Gia tốc trọng trường (m/s^2)
m = 0.5;        % Khối lượng Quadcopter (kg)
l = 0.25;       % Chiều dài cánh tay (Arm length) từ tâm đến động cơ (m)
h = 0.05;       % Chiều cao của khối lượng (Height for drag/CoG) (m)

% === 2. MÔ-MEN QUÁN TÍNH (MOMENTS OF INERTIA) ===
% Giả định là khối chữ nhật đối xứng
Ixx = 4.856E-3; % Mô-men quán tính quanh trục X (kg*m^2)
Iyy = 4.856E-3; % Mô-men quán tính quanh trục Y (kg*m^2)
Izz = 8.801E-3; % Mô-men quán tính quanh trục Z (kg*m^2)
I = diag([Ixx, Iyy, Izz]); % Ma trận quán tính

% === 3. HỆ SỐ ĐỘNG CƠ VÀ CÁNH QUẠT ===
% Các hệ số này xác định mối quan hệ giữa tốc độ động cơ và lực/mô-men xoắn
kf = 3.13E-5;   % Hệ số lực đẩy (Thrust coefficient) (N/(rad/s)^2)
km = 7.5E-7;    % Hệ số mô-men cản (Drag moment coefficient) (N*m/(rad/s)^2)

% === 4. THAM SỐ CẢM BIẾN (IMU) ===
accel_noise_std = 0.02; % Độ lệch chuẩn nhiễu gia tốc kế (m/s^2)
gyro_noise_std = 0.001; % Độ lệch chuẩn nhiễu Gyro (rad/s)
gyro_bias = [0; 0; 0];  % Độ lệch ban đầu của Gyro (rad/s)

% === 5. THAM SỐ BỘ LỌC AHRS ===
tau_ahrs = 0.98; % Hằng số thời gian bộ lọc bổ sung
dt = 0.01;       % Chu kỳ lấy mẫu (Sample Time) cho bộ lọc và các khối rời rạc

% === 6. THAM SỐ MÔ PHỎNG CHUNG ===
sim_stop_time = 10; % Thời gian chạy mô phỏng (s)