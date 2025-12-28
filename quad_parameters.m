%% Tham số Vật lý Cơ bản
m = 1.5;    % Khối lượng của drone (kg)
g = 9.81;   % Gia tốc trọng trường (m/s^2)

%% Tham số Cánh tay đòn và Lực
l = 0.25;   % Khoảng cách từ tâm đến motor (cánh tay đòn, m)
b = 1.14e-7; % Hệ số lực cất cánh (Thrust Coefficient)
d = 1.1e-6;  % Hệ số mô-men xoắn kéo (Drag/Moment Coefficient)

%% Ma trận Quán tính I
% Giả sử là ma trận đường chéo (sử dụng khối lượng và hình dạng vật lý)
Ixx = 2.32e-3; % Quán tính quanh trục X
Iyy = 2.32e-3; % Quán tính quanh trục Y
Izz = 4.00e-3; % Quán tính quanh trục Z
I = diag([Ixx, Iyy, Izz]); 
I_Inverse = inv(I); % Ma trận nghịch đảo của I 

%% Chạy File
clc;
disp('Các tham số drone đã được tải vào Workspace.');