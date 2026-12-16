%% QUESTION 4(b) - Stap 1: Bereken LQR gains voor robot.cpp
clear; clc;

Ts = 0.01; l = 0.135; g = 9.81;
Ac = [0 0 0; 0 0 1/l; 0 -g 0];
Bc = [1; -1/l; 0];
sys_d = c2d(ss(Ac, Bc, eye(3), zeros(3,1)), Ts, 'zoh');
Ad = sys_d.A; Bd = sys_d.B;

% Kies max. 4 combinaties van Q_lqr en R_lqr
Q_list = {
    diag([10, 5, 2]),    
    diag([40,  5,   2]),   
    diag([40, 25, 10]),  
    diag([40, 25, 10])  
};
R_list = [1, 1, 1, 15];

for i = 1:length(R_list)
    [K, ~, ~] = dlqr(Ad, Bd, Q_list{i}, R_list(i));
    fprintf('Design %d -> Kfb = { %.4ff, %.4ff, %.4ff } | Kff = { %.4ff }\n', ...
            i, K(1), K(2), K(3), K(1));
end

%% QUESTION 4(b) - Stap 2: Plot gemeten stapresponsies en stuursignaal uit CSV
clear; clc; close all;

l = 0.135; % [m] - aangepast van 0.195 naar 0.135 m
lijnstijl = {'-', '--', ':', '-.'};

files = { ...
    'q4b design 1.csv', ...
    'q4b design 2.csv', ...
    'q4b design 3.csv', ...
    'q4b design 4.csv'  ...
};

labels = { ...
    'Design 1 (K_{fb}=[2.8445, -2.2415, 0.9378])', ...
    'Design 2 (K_{fb}=[5.6431, -2.0515, 1.1917])', ...
    'Design 3 (K_{fb}=[5.0998, -4.1561, 2.3944])', ...
    'Design 4 (K_{fb}=[1.5322, -1.4298, 0.3888])'  ...
};

fig_z = figure('Color', 'w'); hold on; grid on; box on;
fig_v = figure('Color', 'w'); hold on; grid on; box on;

for i = 1:numel(files)
    % Lees de CSV met regel 2 als variabele-namen en sla regel 1 (QGPIORecord) over
    opts = detectImportOptions(files{i}, 'FileType', 'text', 'NumHeaderLines', 1);
    opts.VariableNamesLine = 2;
    opts.DataLines = [3, Inf];
    tbl = readtable(files{i}, opts);

    t_abs = (tbl.Time - tbl.Time(1)) / 1000; % Tijd vanaf begin opname [s]

    x_meas     = tbl.y1;
    theta_meas = tbl.y2;
    v_cmd      = tbl.v;
    z_meas     = x_meas + l * theta_meas;

    % Lijn uit op het eerste moment dat v_cmd duidelijk van 0 afwijkt (stapmoment = 0 s)
    idx_step = find(abs(v_cmd - v_cmd(1)) > 0.05, 1, 'first');
    if isempty(idx_step)
        t_plot = t_abs;
    else
        t_plot = t_abs - t_abs(idx_step);
    end

    figure(fig_z);
    plot(t_plot, z_meas, 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 1.4, ...
         'DisplayName', labels{i});

    figure(fig_v);
    plot(t_plot, v_cmd, 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 1.4, ...
         'DisplayName', labels{i});
end

figure(fig_z);
xlabel('Time relative to step [s]');
ylabel('Pendulum mass position z [m]');
title('Measured Step Response for Varying LQR Q/R (l = 0.135 m)');
legend('Location', 'best');
xlim([-1 8]);

figure(fig_v);
xlabel('Time relative to step [s]');
ylabel('Requested velocity v [m/s]');
title('Requested Actuator Velocity Command (l = 0.135 m)');
legend('Location', 'best');
xlim([-1 8]);