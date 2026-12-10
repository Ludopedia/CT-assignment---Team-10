%% Assignment 4 - MATLAB Postprocessing & LQR Design (Questions 3c, 3d & 4b)
clear; clc; close all;

Ts = 0.01;
l  = 0.195;
g  = 9.81;

if ~exist('Images', 'dir'), mkdir('Images'); end

%% ========================================================================
%% QUESTION 3(c): Vergelijking van tot 4 Q/R-combinaties per toestand
%% ========================================================================
% Zorg dat KalmanExperiment_2.m in je MATLAB-pad staat.
% Pas n_exp aan naar het aantal CSV-files dat je voor 3(c) hebt opgenomen (max. 4).
n_exp = 4;
line_styles = {'-', '--', ':', '-.'};
ke_list = cell(1, n_exp);
labels_3c = cell(1, n_exp);

for i = 1:n_exp
    % Je kunt R hier vooraf vastzetten zodat createfromQRC45() niet steeds vraagt:
    R = diag([1e-6, 1e-5]); %#ok<NASGU>
    fprintf('Selecteer CSV-bestand #%d voor Question 3(c)...\n', i);
    ke_list{i} = KalmanExperiment.createfromQRC45();
    labels_3c{i} = sprintf('Experiment %d', i);
end

state_names  = {'\hat{x}_1 [m]', '\hat{x}_2 = \hat{\theta} [rad]', '\hat{x}_3 [m/s]'};
state_titles = {'State 1: Cart Position \hat{x}', 'State 2: Pendulum Angle \hat{\theta}', 'State 3: Velocity State \hat{\xi}_3'};
file_3c      = {'Images/q3c_state1_x.png', 'Images/q3c_state2_theta.png', 'Images/q3c_state3_xi3.png'};

for s = 1:3
    figure('Units', 'centimeters', 'Position', [5 5 15 9]);
    hold on; grid on; box on;
    for i = 1:n_exp
        t_i = ke_list{i}.t - ke_list{i}.t(1);
        plot(t_i, ke_list{i}.x(s, :), 'k', 'LineStyle', line_styles{i}, ...
             'LineWidth', 1.4, 'DisplayName', labels_3c{i});
    end
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel(state_names{s}, 'FontWeight', 'bold');
    title(state_titles{s}, 'FontWeight', 'bold');
    legend('Location', 'best');
    exportgraphics(gcf, file_3c{s}, 'Resolution', 300);
end

%% ========================================================================
%% QUESTION 3(d): Onzekerheid (95% CI) MET en ZONDER wielencoders
%% ========================================================================
% Deel 1: MET wielencoders (gebruik je gekozen experiment uit 3(c))
R = diag([1e-6, 1e-5]); %#ok<NASGU>
fprintf('Selecteer CSV-bestand MET wielencoder voor Question 3(d)...\n');
ke_with_enc = KalmanExperiment.createfromQRC45();

figure('Units', 'centimeters', 'Position', [5 5 16 11]);
subplot(2,1,1);
ke_with_enc.plotmeasurements(1, 0.95); hold on;
ke_with_enc.plotstates(1, 0.95);
ylabel('Position x, \hat{x} [m]', 'FontWeight', 'bold');
title('With Wheel Encoder: x & \hat{x} (95% CI)', 'FontWeight', 'bold');
grid on; box on;

subplot(2,1,2);
ke_with_enc.plotmeasurements(2, 0.95); hold on;
ke_with_enc.plotstates(2, 0.95);
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Angle \theta, \hat{\theta} [rad]', 'FontWeight', 'bold');
title('With Wheel Encoder: \theta & \hat{\theta} (95% CI)', 'FontWeight', 'bold');
grid on; box on;
exportgraphics(gcf, 'Images/lkf_with_encoders.png', 'Resolution', 300);

% Deel 2: ZONDER wielencoder (gebruik [R_theta 0; 0 0] in de prompt van createfromQRC45)
R = diag([1e-5, 0]); %#ok<NASGU>
fprintf('Selecteer CSV-bestand ZONDER wielencoder voor Question 3(d)...\n');
ke_no_enc = KalmanExperiment.createfromQRC45();

% plotstates opent per toestand een eigen figuur (max 3 figuren)
ke_no_enc.plotstates(1:3, 0.95);
exportgraphics(gcf, 'Images/lkf_no_wheel_encoder.png', 'Resolution', 300);

%% ========================================================================
%% QUESTION 4(b): Discrete ZOH LQR-ontwerp & gains voor robot.cpp
%% ========================================================================
Ac = [0,  0,    0;
      0,  0,    1/l;
      0, -g,    0];
Bc = [1; -1/l; 0];
Cc = [1,  0,    0;
      0,  1,    0];
sys_d = c2d(ss(Ac, Bc, Cc, zeros(2,1)), Ts, 'zoh');
Ad = sys_d.A;
Bd = sys_d.B;

% Tot 4 Q_lqr / R_lqr combinaties om te testen en vergelijken
Q_lqr_list = {
    diag([1,   1,   1]), ...
    diag([25,  0,   0]), ...
    diag([15,  20,  10]), ...
    diag([100, 50,  20])
};
R_lqr_list = [1, 1, 1, 1];
Cz = [1, l, 0];

fprintf('\n=== QUESTION 4(b): LQR GAINS (Kfb en Kff = K1) ===\n');
for i = 1:length(R_lqr_list)
    [Ki, ~, ~] = dlqr(Ad, Bd, Q_lqr_list{i}, R_lqr_list(i));
    Npi = Ki(1);
    fprintf('Design %d: Kfb = [%.4f, %.4f, %.4f], Kff = %.4f\n', ...
            i, Ki(1), Ki(2), Ki(3), Npi);
end

% Gesimuleerde vergelijking van stapresponsie z_k en stuurcommando v_k (max 4 designs)
t_sim = 0:Ts:3.5;
r_step = 0.20 * ones(size(t_sim)); % Stapreferentie r = 0.20 m

figure('Units', 'centimeters', 'Position', [5 5 16 9]);
hold on; grid on; box on;
plot(t_sim, r_step, 'k-.', 'LineWidth', 1.2, 'DisplayName', 'Reference r = 0.20 m');
for i = 1:length(R_lqr_list)
    [Ki, ~, ~] = dlqr(Ad, Bd, Q_lqr_list{i}, R_lqr_list(i));
    sys_cl = ss(Ad - Bd*Ki, Bd*Ki(1), Cz, 0, Ts);
    z_out = lsim(sys_cl, r_step, t_sim);
    plot(t_sim, z_out, 'k', 'LineStyle', line_styles{i}, 'LineWidth', 1.4, ...
         'DisplayName', sprintf('Design %d', i));
end
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Pendulum mass position z_k [m]', 'FontWeight', 'bold');
title('LQR Step Response for Varying Q and R', 'FontWeight', 'bold');
legend('Location', 'best');
exportgraphics(gcf, 'Images/lqr_step_response.png', 'Resolution', 300);

figure('Units', 'centimeters', 'Position', [5 5 16 9]);
hold on; grid on; box on;
for i = 1:length(R_lqr_list)
    [Ki, ~, ~] = dlqr(Ad, Bd, Q_lqr_list{i}, R_lqr_list(i));
    sys_v = ss(Ad - Bd*Ki, Bd*Ki(1), -Ki, Ki(1), Ts);
    v_out = lsim(sys_v, r_step, t_sim);
    plot(t_sim, v_out, 'k', 'LineStyle', line_styles{i}, 'LineWidth', 1.4, ...
         'DisplayName', sprintf('Design %d', i));
end
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Commanded velocity v_k [m/s]', 'FontWeight', 'bold');
title('Requested Actuator Velocity Command v_k', 'FontWeight', 'bold');
legend('Location', 'best');
exportgraphics(gcf, 'Images/lqr_control_signal.png', 'Resolution', 300);