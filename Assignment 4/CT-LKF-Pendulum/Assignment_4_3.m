%% Assignment 4 - Question 3: ZOH Model & Kalman Filter Simulation/Analysis
clear; clc; close all;

%% 1. Discrete ZOH State-Space Model (Ts = 0.01 s, l = 0.195 m, g = 9.81 m/s^2)
Ts = 0.01;
l  = 0.195;
g  = 9.81;

Ac = [0,  0,    0;
      0,  0,    1/l;
      0, -g,    0];
Bc = [1; -1/l; 0];
Cc = [1,  0,    0;
      0,  1,    0];
Dc = zeros(2,1);

sys_c = ss(Ac, Bc, Cc, Dc);
sys_d = c2d(sys_c, Ts, 'zoh');
Ad = sys_d.A;
Bd = sys_d.B;
Cd = sys_d.C;
Dd = sys_d.D;

fprintf('=== ASSIGNMENT 4 - QUESTION 3: DISCRETE ZOH MATRICES ===\n');
disp('Ad ='); disp(Ad);
disp('Bd ='); disp(Bd);
disp('Cd ='); disp(Cd);

%% 2. Kalman Filter Design & Open-Loop Trajectory Simulation
% Proces- en meetruis covariantiematrices (pas aan op basis van jullie ruismeting / experimenten)
Qd = diag([1e-5, 1e-6, 1e-4]);
Rd = diag([1e-5, 1e-5]);

% Bereken steady-state Kalman gain L_kf via DARE
[P_ss, ~, ~] = dare(Ad', Cd', Qd, Rd);
L_kf = (P_ss * Cd') / (Cd * P_ss * Cd' + Rd); % Correction gain (2x3)

% Voorbeeld van een voorgeschreven snelheidsprofiel v[k] over tijd
t = 0:Ts:4;
N = length(t);
v_cmd = zeros(N, 1);
v_cmd(t >= 0.5 & t < 2.0) = 0.25;   % [m/s]
v_cmd(t >= 2.0 & t < 3.5) = -0.25;  % [m/s]

% Simuleer ware toestanden x_true en geschatte toestanden x_hat
x_true = zeros(3, N);
x_hat  = zeros(3, N);
y_meas = zeros(2, N);

P_hat = diag([1e-4, 1e-4, 1e-4]);
rng(42); % Vaste seed voor reproduceerbare meetruis
w_noise = chol(Qd, 'lower') * randn(3, N);
v_noise = chol(Rd, 'lower') * randn(2, N);

for k = 1:N-1
    % Ware plant (zonder ruis voor zuivere referentie, met ruis in meting)
    x_true(:, k+1) = Ad * x_true(:, k) + Bd * v_cmd(k);
    y_meas(:, k)   = Cd * x_true(:, k) + v_noise(:, k);

    % Correction stap (meting y_meas(:,k))
    nu_k = y_meas(:, k) - Cd * x_hat(:, k);
    S_k  = Cd * P_hat * Cd' + Rd;
    K_k  = P_hat * Cd' / S_k;
    x_hat(:, k) = x_hat(:, k) + K_k * nu_k;
    P_hat = (eye(3) - K_k * Cd) * P_hat;

    % Prediction stap (input v_cmd(k))
    x_hat(:, k+1) = Ad * x_hat(:, k) + Bd * v_cmd(k);
    P_hat = Ad * P_hat * Ad' + Qd;
end
y_meas(:, N) = Cd * x_true(:, N) + v_noise(:, N);

%% 3. Zwart-Wit Plots met Verschillende Lijnstijlen (voor Question 3)
if ~exist('Images', 'dir'), mkdir('Images'); end

figure('Units', 'centimeters', 'Position', [5 5 15 13]);

subplot(3,1,1);
hold on; grid on; box on;
plot(t, x_true(1,:), 'k-',  'LineWidth', 1.5, 'DisplayName', 'True x_1 [m]');
plot(t, x_hat(1,:),  'k--', 'LineWidth', 1.3, 'DisplayName', 'Est. \hat{x}_1 [m]');
plot(t, y_meas(1,:), 'k:',  'LineWidth', 1.1, 'DisplayName', 'Meas. y_1 [m]');
ylabel('Position [m]', 'FontWeight', 'bold');
title('Question 3: Cart Position & Measurements', 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 8);

subplot(3,1,2);
hold on; grid on; box on;
plot(t, x_true(2,:), 'k-',  'LineWidth', 1.5, 'DisplayName', 'True \theta = x_2 [rad]');
plot(t, x_hat(2,:),  'k--', 'LineWidth', 1.3, 'DisplayName', 'Est. \hat{x}_2 [rad]');
plot(t, y_meas(2,:), 'k:',  'LineWidth', 1.1, 'DisplayName', 'Meas. y_2 [rad]');
ylabel('Angle [rad]', 'FontWeight', 'bold');
title('Pendulum Angle & Measurements', 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 8);

subplot(3,1,3);
hold on; grid on; box on;
plot(t, x_true(3,:), 'k-',  'LineWidth', 1.5, 'DisplayName', 'True x_3 [m/s]');
plot(t, x_hat(3,:),  'k--', 'LineWidth', 1.3, 'DisplayName', 'Est. \hat{x}_3 [m/s]');
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('State x_3 [m/s]', 'FontWeight', 'bold');
title('Pendulum Mass Velocity State x_3', 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 8);

exportgraphics(gcf, 'Images/Ass4_Q3_kalman_states.png', 'Resolution', 300);