% Khối lượng (Mass)
m = 1.5; % Ví dụ: 1.5 kg

% Ma trận Quán tính (Inertia)
I = diag([0.02, 0.02, 0.04]); % Ví dụ: [Ixx, Iyy, Izz]
I_Inverse = inv(I); % Ma trận nghịch đảo