%% QUESTION 4(b) - Stap 1: Bereken LQR gains voor robot.cpp
clear; clc;

Ts = 0.01; l = 0.195; g = 9.81;
Ac = [0 0 0; 0 0 1/l; 0 -g 0];
Bc = [1; -1/l; 0];
sys_d = c2d(ss(Ac, Bc, eye(3), zeros(3,1)), Ts, 'zoh');
Ad = sys_d.A; Bd = sys_d.B;

% Kies max. 4 combinaties van Q_lqr en R_lqr
Q_list = {
    diag([1,   1,   1]), ...
    diag([25,  1e-3,   1e-3]), ...
    diag([15,  20,  10]), ...
    diag([100, 50,  20])
};
R_list = [1, 1, 1, 1];

for i = 1:length(R_list)
    [K, ~, ~] = dlqr(Ad, Bd, Q_list{i}, R_list(i));
    fprintf('Design %d -> Kfb = { %.4ff, %.4ff, %.4ff } | Kff = { %.4ff }\n', ...
            i, K(1), K(2), K(3), K(1));
end

%% QUESTION 4(b) - Stap 2: Plot gemeten stapresponsies en stuursignaal uit CSV
clear; clc; close all;

l = 0.195;
n_exp = 4; % Aantal geteste LQR-designs (max. 4)
lijnstijl = {'-', '--', ':', '-.'};

fig_z = figure; hold on; grid on; box on;
fig_v = figure; hold on; grid on; box on;

for i = 1:n_exp
    [file, path] = uigetfile('*.csv', ['Kies CSV voor LQR Design ' num2str(i)]);
    if isequal(file, 0), break; end
    
    tbl = readtable(fullfile(path, file));
    t = (tbl{:, 1} - tbl{1, 1}) / 1000; % Tijd in seconden vanaf 0 s
    
    % Pas de kolomnamen hieronder aan naar jullie labels in QRC:
    % Bijv. y1 = x_meas, y2 = theta_meas, en v = desiredVelocityCart(0)
    x_meas     = tbl.y1;
    theta_meas = tbl.y2;
    v_cmd      = tbl.v;   % Geef kanaal 0 in QRC het label 'v'
    
    z_meas = x_meas + l * theta_meas; % Slingerpositie z_k = x_k + l*theta_k
    
    figure(fig_z);
    plot(t, z_meas, 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 1.4, ...
         'DisplayName', ['Design ' num2str(i)]);
         
    figure(fig_v);
    plot(t, v_cmd, 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 1.4, ...
         'DisplayName', ['Design ' num2str(i)]);
end

figure(fig_z);
xlabel('Time [s]'); ylabel('Pendulum mass position z [m]');
title('Measured Step Response for Varying LQR Q/R');
legend('Location', 'best');

figure(fig_v);
xlabel('Time [s]'); ylabel('Requested velocity v [m/s]');
title('Requested Actuator Velocity Command');
legend('Location', 'best');
