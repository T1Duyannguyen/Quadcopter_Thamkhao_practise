%% =========================================================
%  QUADCOPTER SIMULATION - TWO CASES COMPARISON
%  Case 1: Attitude control only (unstable position)
%  Case 2: Position + Attitude control (stable hover)
%% =========================================================
clear; clc; close all;

%% -------- Simulation time --------
dt = 0.005;
t = 0:dt:10;
N = numel(t);

%% -------- Physical parameters --------
param.m  = 1.2;
param.g  = 9.81;
param.L  = 0.23;
param.k  = 2.5e-5;
param.b  = 1e-6;
param.kd = 0.25;
param.I  = diag([0.02 0.02 0.04]);

%% =========================================================
%% ====================== CASE 1 ===========================
%% ========== ATTITUDE CONTROL ONLY ========================
%% =========================================================
pos1 = [0;0;10];
vel1 = zeros(3,1);
eul1 = zeros(3,1);
eul_dot1 = deg2rad(5*randn(3,1));
omega1 = zeros(3,1);

pos1_log = zeros(3,N);
eul1_log = zeros(3,N);

for k = 1:N

    % ----- Attitude PID -----
    Kp = 3; Kd = 4;
    err = Kp*eul1 + Kd*eul_dot1;

    Ttot = param.m*param.g/param.k;
    motor = error_to_motor(err, Ttot);

    % ----- Dynamics -----
    omega1 = thetadot2omega(eul_dot1, eul1);
    omega_dot = angular_acceleration(motor, omega1, param);
    omega1 = omega1 + dt*omega_dot;
    eul_dot1 = omega2thetadot(omega1, eul1);
    eul1 = eul1 + dt*eul_dot1;

    acc = linear_acceleration(motor, eul1, vel1, param);
    vel1 = vel1 + dt*acc;
    pos1 = pos1 + dt*vel1;

    pos1_log(:,k) = pos1;
    eul1_log(:,k) = eul1;
end

%% =========================================================
%% ====================== CASE 2 ===========================
%% ======== POSITION + ATTITUDE CONTROL ====================
%% =========================================================
pos2 = [0;0;10];
vel2 = zeros(3,1);
eul2 = zeros(3,1);
eul_dot2 = zeros(3,1);
omega2 = zeros(3,1);

pos2_log = zeros(3,N);
eul2_log = zeros(3,N);

pos_ref = [0;0;10];

Kp_pos = diag([1.2 1.2 4]);
Kd_pos = diag([1.5 1.5 3]);

Kp_att = diag([6 6 2]);
Kd_att = diag([4 4 1.5]);

for k = 1:N

    % ----- Position controller -----
    pos_err = pos_ref - pos2;
    vel_err = -vel2;
    acc_cmd = Kp_pos*pos_err + Kd_pos*vel_err + [0;0;param.g];

    phi_ref   = ( acc_cmd(1) ) / param.g;
    theta_ref = ( acc_cmd(2) ) / param.g;
    att_ref = [phi_ref; theta_ref; 0];

    % ----- Attitude controller -----
    att_err = att_ref - eul2;
    rate_err = -eul_dot2;
    tau = Kp_att*att_err + Kd_att*rate_err;

    Ttot = param.m*acc_cmd(3)/(cos(eul2(1))*cos(eul2(2)));
    motor = motor_mixer(Ttot, tau, param);

    % ----- Dynamics -----
    omega2 = thetadot2omega(eul_dot2, eul2);
    omega_dot = angular_acceleration(motor, omega2, param);
    omega2 = omega2 + dt*omega_dot;
    eul_dot2 = omega2thetadot(omega2, eul2);
    eul2 = eul2 + dt*eul_dot2;

    acc = linear_acceleration(motor, eul2, vel2, param);
    vel2 = vel2 + dt*acc;
    pos2 = pos2 + dt*vel2;

    pos2_log(:,k) = pos2;
    eul2_log(:,k) = eul2;
end

%% =========================================================
%% ======================= PLOTS ===========================
%% =========================================================
figure;
subplot(2,1,1)
plot(t, rad2deg(eul1_log)); grid on
title('CASE 1: Attitude only');
ylabel('Angle (deg)');
legend('Roll','Pitch','Yaw')

subplot(2,1,2)
plot(t, rad2deg(eul2_log)); grid on
title('CASE 2: Position + Attitude');
ylabel('Angle (deg)');
xlabel('Time (s)')

figure;
subplot(2,1,1)
plot(t, pos1_log); grid on
title('CASE 1: Position drift');
ylabel('Position (m)');
legend('x','y','z')

subplot(2,1,2)
plot(t, pos2_log); grid on
title('CASE 2: Position hold');
ylabel('Position (m)');
xlabel('Time (s)')

%% =========================================================
%% ===================== FUNCTIONS =========================
%% =========================================================
function acc = linear_acceleration(motor, eul, vel, param)
    R = rotation_matrix(eul);
    T = R*[0;0;param.k*sum(motor)];
    acc = [0;0;-param.g] + T/param.m - param.kd*vel;
end

function omega_dot = angular_acceleration(motor, omega, param)
    tau = body_torque(motor, param);
    omega_dot = param.I \ (tau - cross(omega,param.I*omega));
end

function tau = body_torque(m, p)
    tau = [
        p.L*p.k*(m(1)-m(3));
        p.L*p.k*(m(2)-m(4));
        p.b*(m(1)-m(2)+m(3)-m(4))
    ];
end

function R = rotation_matrix(e)
    phi=e(1); th=e(2); psi=e(3);
    Rz=[cos(psi) -sin(psi) 0; sin(psi) cos(psi) 0; 0 0 1];
    Ry=[cos(th) 0 sin(th); 0 1 0; -sin(th) 0 cos(th)];
    Rx=[1 0 0; 0 cos(phi) -sin(phi); 0 sin(phi) cos(phi)];
    R=Rz*Ry*Rx;
end

function w = thetadot2omega(td,e)
    phi=e(1); th=e(2);
    T=[1 0 -sin(th);0 cos(phi) cos(th)*sin(phi);0 -sin(phi) cos(th)*cos(phi)];
    w=T*td;
end

function td = omega2thetadot(w,e)
    phi=e(1); th=e(2);
    T=[1 sin(phi)*tan(th) cos(phi)*tan(th);0 cos(phi) -sin(phi);0 sin(phi)/cos(th) cos(phi)/cos(th)];
    td=T*w;
end

function m = error_to_motor(err,T)
    m=T/4*ones(4,1);
    m(1)=m(1)-err(1)+err(3);
    m(2)=m(2)-err(2)-err(3);
    m(3)=m(3)+err(1)+err(3);
    m(4)=m(4)+err(2)-err(3);
    m=max(m,0);
end

function m = motor_mixer(T,tau,p)
    m=zeros(4,1);
    m(1)=T/4 - tau(2)/(2*p.L*p.k) + tau(3)/(4*p.b);
    m(2)=T/4 - tau(1)/(2*p.L*p.k) - tau(3)/(4*p.b);
    m(3)=T/4 + tau(2)/(2*p.L*p.k) + tau(3)/(4*p.b);
    m(4)=T/4 + tau(1)/(2*p.L*p.k) - tau(3)/(4*p.b);
    m=max(m,0);
end
