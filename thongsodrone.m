% 1. Định nghĩa các Biến Động lực học (Drone_dynamics)
m = 1.5;            % Khối lượng (Mass)
g = 9.81;           % Gia tốc trọng trường
I = diag([0.02, 0.02, 0.04]); % Ma trận Quán tính (Ixx, Iyy, Izz)
I_Inverse = inv(I); % Ma trận Quán tính nghịch đảo

% 2. Định nghĩa các Biến Mô tơ (Motor_to_Ftau)
b = 1.9e-6;         % Hệ số lực đẩy
l = 0.25;           % Chiều dài cánh tay đòn
d = 2.4e-8;         % Hệ số mô-men xoắn
T_matrix = [b, b, b, b; 
            0, -b*l, 0, b*l; 
            0, b*l, 0, -b*l; 
            d, -d, -d, d];