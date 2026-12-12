%% Project Main Code
clc; clear; close all

Ts = 0.01;

%% Initialize constants
% ----- Orbital parameters ------
theta0 = 0;                 % Initial true anomaly (from Greenwich)
e = 0.1;                    % Orbit eccentricity
R_E = astroConstants(23);   % Radius of the Earth
h = 600;                    % Orbiting altitude
a = R_E + h;                % S/C semi-major axis
mu_E = astroConstants(13);  % Gravitational constant of the Earth
i = (97.8)*pi/180;            % Orbit inclination
n_orb = sqrt(mu_E/a^3);     % Angular rate
T_orb = 2*pi/n_orb;         % Orbital period

T_sun = 1*365*24*3600;      % Orbital period of the Earth around the Sun
n_sun = 2*pi/T_sun;         % Angular rate of the Earth around the Sun
i_ecl = 23.45*pi/180;       % Inclination of the ecliptic plane
mu_Sun = astroConstants(4); % Gravitational constant of the Sun
r_sun = (mu_Sun/n_sun^2)^(1/3); % Average distance of the Earth from the Sun

% ----- Attitude parameters -----
% Initial attitude relative to LVLH [deg]
roll0  = 45;
pitch0 = -30;
yaw0   = 60;

% Elementary rotation matrices
Rx = [1  0            0;
      0  cosd(roll0)  sind(roll0);
      0 -sind(roll0)  cosd(roll0)];

Ry = [cosd(pitch0)  0 -sind(pitch0);
      0            1  0;
      sind(pitch0)  0  cosd(pitch0)];

Rz = [cosd(yaw0)  sind(yaw0)  0;
     -sind(yaw0)  cosd(yaw0)  0;
      0           0           1];

% Initial attitude (3-2-1 Euler angle convention)
A_BL0 = Rx * Ry * Rz;

% Desired attitude
Ad = eye(3);

% Initial LVLH attitude relative to inertial frame
% Assumes radial, along-track, orbit-normal axes at theta0 = 0
A_LN0 = [1  0       0;
         0  cos(i)  sin(i);
         0 -sin(i)  cos(i)];

% Initial body attitude relative to inertial frame
A0 = A_BL0 * A_LN0;

% Spacecraft inertia [kg*m^2]
Ix = 0.2887;
Iy = 0.2582;
Iz = 0.2292;
I = diag([Ix,Iy,Iz]);

% Initial true anomaly rate [rad/s]
thetaDot0 = n_orb * (1 + e*cos(theta0))^2 / (1-e^2)^(3/2);

% Initial angular velocities [rad/s]
w_LN_L0 = [0; 0; thetaDot0];

% Initial relative angular velocity [deg/s]
wx0 = 5;
wy0 = 20;
wz0 = -30;

w_BL_B0 = deg2rad([wx0; wy0; wz0]);

w0 = w_BL_B0 + A_BL0*w_LN_L0;

% ----- Solar Radiation Pressure parameters -----
c = astroConstants(5)*1000;     % Speed of light in the vacuum
Fe = 1358;                      % Average pressure due to radiation
P_srp = Fe/c;                       % Power per unit surface

N_B = [ 1 0 0;    % b1
        0 1 0;    % b2
       -1 0 0;    % b3
        0 -1 0;   % b4
        0 0 1;    % b5
        0 0 -1;   % b6
        0 1 0;    % p1
        0 -1 0;   % p2
        0 1 0;    % p3
        0 -1 0;   % p4
        0 1 0;    % p5
        0 -1 0;   % p6
        0 1 0;    % p7
        0 -1 0;   % p8
];

rho_s = [0.5; 0.5; 0.5; 0.5; 0.5; 0.5; 0.1; 0.1; 0.1; 0.1; 0.1; 0.1; 0.1; 0.1];
rho_d = 0.1;

Areas = [3e-2; 2e-2; 3e-2; 2e-2; 6e-2; 6e-2; 2e-2; 2e-2; 2e-2; 2e-2; 8e-2; 8e-2; 8e-2; 8e-2];

r_Fi = [ 10 0 0;
         0 15 0;
        -10 0 0;
         0 -15 0;
         0 0 5;
         0 0 -5;
         20 15 0;
         20 15 0;
         -20 15 0;
         -20 15 0;
         0 15 25;
         0 15 25;
         0 15 -25;
         0 15 -25]./100;

CM_shift = [0; 0; 0.2];

% ------ Thrust Model Setup ------
ton = 0.1;      % Switch on time in [s]
toff = 0.08;    % Switch off time in [s]

d_1 = ton/10;
d_2 = toff/10;

K_T = 0.95;     % Thrusters Efficiency
max_T = 0.05;    % Maximum thrust of each thruster

     % Sampling time ???
D = 0.0002;     % ????

Tcommand = [10;2];

T_bias = 0.001;  % Bias of the thrusters in [N]
SNF_T = 10;

% ----- Thrusters -----
U = 10 / 100;
% Thrusters positions
r_N1 = [0.2; -1.5; -1] * U;
r_N2 = [0.5; -1.5; -0.9] * U;
r_N3 = [0.5; -1.5; 0.9] * U;
r_N4 = [0.2; -1.5; 1] * U;
r_N5 = [-0.5; -1.5; 0.9] * U;
r_N6 = [0.5; -1.5; -0.9] * U;


% Thrust directions
u_N1 = [0;0;-1];
u_N2 = [1;0;0];
u_N3 = [1;0;0];
u_N4 = [0;0;1];
u_N5 = [-1;0;0];
u_N6 = [-1;0;0];

% R matrix:
R_thr = [cross(r_N1, u_N1), cross(r_N2, u_N2), cross(r_N3, u_N3), cross(r_N4, u_N4), cross(r_N5, u_N5), cross(r_N6, u_N6)];
R_thr_inv = pinv(R_thr);
R_null = null(R_thr);

% ----- Dipole model -----
alpha = deg2rad(11.5);              % Inclination of the dipole
j_b = [ 0.01; 0.05; 0.01 ]*1e-9 ;   % Magnetic dipole moment [A*m^2]

g0 = -29350;                        % IGRF Gaussian coefficients for 2025
g1 = -1410.3;
h1 = 4545.5;

H_0 = sqrt(g0^2 + g1^2 + h1^2);
c_magnetic = ((R_E)^3)*H_0 ;

omega_Earth = 7.292115090e-5;      % Angular rate of the Earth

%% Controller - slew maneuver
correction = 1;

max_Mx = 0.05 * U;              % Max torque able to produce around the x axis
max_My = 2 * 0.9 * 0.05 * U;    % Max torque able to produce around the y axis
max_Mz = 2 * 0.05 * 1.5 * U;    % Max torque able to produce around the z axis

e_max = 1;  % Max slew angle (1 = 90deg)
xi = 0.7;   % Damping

wn = sqrt([max_Mx/Ix; max_My/Iy; max_Mz/Iz]);

kp = [wn(1)^2*Ix; wn(2)^2*Iy; wn(3)^2*Iz];
kd = 2 * xi .* [wn(1)*Ix; wn(2)*Iy; wn(3)*Iz];

%% Plain LVLH LQR (continuous -> discrete)

n = n_orb;

% Inertia (use your Ix,Iy,Iz from workspace)
I_body = diag([Ix, Iy, Iz]);

% Build the coupling matrix Cc such that:
% I*alpha_dd + Cc*alpha_d + Kk*alpha = u
Cc = zeros(3);
Cc(1,2) = n*(Iz - Iy - Ix);
Cc(2,1) = n*(Ix + Iy - Iz);
% Cc(3,:) = 0 from your third equation

% Build stiffness matrix Kk such that:
% ... + Kk*alpha = u
Kk = zeros(3);
Kk(1,1) = n^2*(Iz - Iy);
Kk(2,2) = n^2*(Iz - Ix);
% Kk(3,3) = 0 from your third equation

% First-order state-space with x = [alpha; alpha_dot]
Z3 = zeros(3); I3 = eye(3);

A_c = [ Z3,            I3;
       -I_body\Kk,    -I_body\Cc ];

B_c = [ Z3;
        I_body\eye(3) ];

% Discretize (since you run at Ts)
sysd = c2d(ss(A_c, B_c, eye(6), zeros(6,3)), Ts, 'zoh');
A_d = sysd.A;
B_d = sysd.B;

% "Plain" weights (no special tuning)
Q_lqr = eye(6);
R_lqr = eye(3);

K_lqr = dlqr(A_d, B_d, Q_lqr, R_lqr);

% Control law:
% u = -K_lqr * x


%% De-tumbling Control
% Control law: u = -k1*w - k2*sign(w);

dx = 2.0421e-06; % Maximum disturbance torque about x axis.
dy = 8.9170e-07; % Maximum disturbance torque about y axis.
dz = 1.9178e-06; % Maximum disturbance torque about z axis.

% Design k2 gain
k2x = dx * (1+0.5);
k2y = dy * (1+0.5);
k2z = dz * (1+0.5);

k2 = [k2x; k2y; k2z];

% Design k1 gain
tau = 10;
k1 = [Ix/tau; Iy/tau; Iz/tau];

%% ----- Run model -----

simoutCY = sim("SAD_simulation.slx");
t_CY = simoutCY.tout;
error_CY = simoutCY.error;
w_BL_CY = simoutCY.w_BL;

% Initial and final tracking errors
disp('Initial attitude error:');
disp(error_CY(:,1));
disp('Final attitude error:');
disp(error_CY(:,end));
disp('Initial relative angular velocity [rad/s]:');
disp(w_BL_CY(:,1));
disp('Final relative angular velocity [rad/s]:');
disp(w_BL_CY(:,end));

Mc_CY = simoutCY.Mcommand;
Ft_CY = simoutCY.Ft;
dist_CY = simoutCY.disturbances;
SRP = simoutCY.SRP_torque;
MagneticTorque = simoutCY.MagneticTorque;
GGTorque = simoutCY.GG_torque;

Mx_CY = squeeze(dist_CY(1,1,:));
My_CY = squeeze(dist_CY(2,1,:));
Mz_CY = squeeze(dist_CY(3,1,:));

thruster1_CY = Ft_CY(1,:);
thruster2_CY = Ft_CY(2,:);
thruster3_CY = Ft_CY(3,:);
thruster4_CY = Ft_CY(4,:);
thruster5_CY = Ft_CY(5,:);
thruster6_CY = Ft_CY(6,:);

%% Plot results
tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
nexttile;
hold on
plot(t_CY, error_CY(1,:));
plot(t_CY, error_CY(2,:));
plot(t_CY, error_CY(3,:));
title("Attitude Error")
xlabel("Time [s]")
ylabel("Error [-]")
grid on
hold off

nexttile;
hold on
plot(t_CY, w_BL_CY(1,:));
plot(t_CY, w_BL_CY(2,:));
plot(t_CY, w_BL_CY(3,:));
title("Angular rate Error")
xlabel("Time [s]")
ylabel("Error [rad/s]")
legend('\omega_x', '\omega_y', '\omega_z')
grid on
hold off

figure;
hold on
plot(t_CY, Mc_CY(1,:));
plot(t_CY, Mc_CY(2,:));
plot(t_CY, Mc_CY(3,:));
title("Commanded Torque")
xlabel("Time [s]")
ylabel("Torque [Nm]")
grid on
grid minor
hold off

figure;
hold on
plot(t_CY, thruster1_CY);
plot(t_CY, thruster2_CY);
plot(t_CY, thruster3_CY);
plot(t_CY, thruster4_CY);
plot(t_CY, thruster5_CY);
plot(t_CY, thruster6_CY);
title("Produced Thrust")
xlabel("Time [s]")
ylabel("Thrust [N]")


% ---- Fuel (Isp = 1) mass used -----
mt1_CY = 1e3 * trapz(t_CY, thruster1_CY)/9.81;
mt2_CY = 1e3 * trapz(t_CY, thruster2_CY)/9.81;
mt3_CY = 1e3 * trapz(t_CY, thruster3_CY)/9.81;
mt4_CY = 1e3 * trapz(t_CY, thruster4_CY)/9.81;
mt5_CY = 1e3 * trapz(t_CY, thruster5_CY)/9.81;
mt6_CY = 1e3 * trapz(t_CY, thruster6_CY)/9.81;

total_M_CY = mt1_CY + mt2_CY + mt3_CY + mt4_CY + mt5_CY + mt6_CY;

txt = sprintf([ ...
    'Fuel units used per thruster for any Isp (m_{fuel}·Isp) [g·(N·s/kg)]\n' ...
    'T1: %6.2f\n' ...
    'T2: %6.2f\n' ...
    'T3: %6.2f\n' ...
    'T4: %6.2f\n' ...
    'T5: %6.2f\n' ...
    'T6: %6.2f\n\n' ...
    'Total: %6.2f'], ...
    mt1_CY, mt2_CY, mt3_CY, mt4_CY, mt5_CY, mt6_CY, total_M_CY);

annotation('textbox', ...
    [0.65 0.15 0.3 0.35], ...   % [x y width height] in figure units
    'String', txt, ...
    'FitBoxToText', 'on', ...
    'BackgroundColor', 'w', ...
    'EdgeColor', 'k', ...
    'FontSize', 10);

grid on
grid minor
hold off

figure;
hold on
plot(t_CY, Mx_CY);
plot(t_CY, My_CY);
plot(t_CY, Mz_CY);
title('Disturbances over one orbit');
xlabel('Time [s]');
ylabel('Total Disturbance Moment [Nm]');
legend('Moment about the x-axis', 'Moment about the y-axis', 'Moment about the z-axis')
max_Mx_CY = max(abs(Mx_CY));
max_My_CY = max(abs(My_CY));
max_Mz_CY = max(abs(Mz_CY));
str = "Maximum Mx = " + max_Mx_CY + newline +...
    "Maximum My = " + max_My_CY + newline +...
    "Maximum Mz = " + max_Mz_CY;

annotation('textbox', ...
    [0.70 0.02 0.28 0.15], ...   % bottom-right
    'String', str, ...
    'FitBoxToText','on');

grid on
grid minor

hold off

% Plot Disturbances
figure;
hold on
title('Environmental Disturbances')
plot(t_CY, SRP);
plot(t_CY, MagneticTorque);
plot(t_CY, GGTorque);
xlabel('Time [s]');
ylabel('Torque [Nm]');
legend('SRP Torque', 'Magnetic Field Torque', 'GG Torque')
grid on
grid minor
hold off


%% =========================================================
% 3D ATTITUDE VISUALIZATION
% Desired vs actual body frame in LVLH coordinates
% ==========================================================

% Extract logged attitude history
A_BL_hist = simoutCY.A_BL_log.signals.values;
t_att = simoutCY.A_BL_log.time;
attitudePlayer(t_att, A_BL_hist, Ad);