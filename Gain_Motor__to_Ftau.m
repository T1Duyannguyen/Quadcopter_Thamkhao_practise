% Hệ số Lực Đẩy (N/rad^2/s^2)
b = 1.9e-6; 

% Chiều dài cánh tay đòn (mét)
l = 0.25; 

% Hệ số Mô-men cản/xoắn
d = 2.4e-8; 

% Ma trận T (Thrust matrix)
T_matrix = [b, b, b, b; 
            0, -b*l, 0, b*l; 
            0, b*l, 0, -b*l; 
            d, -d, -d, d];