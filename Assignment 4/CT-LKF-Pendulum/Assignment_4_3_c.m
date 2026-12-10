%% QUESTION 3(c) - Plot de 3 toestanden voor verschillende Q/R runs
clear; clc; close all;

% 1. Vul hier jullie meetruis-matrix R in (zodat createfromQRC45 er niet om vraagt)
R = diag([1e-6, 1e-5]); 

% 2. Laad je CSV-bestanden een voor een in (pas n_exp aan naar hoeveel runs je deed, bv. 3 of 4)
n_exp = 4;
ke = cell(1, n_exp);
for i = 1:n_exp
    disp(['Kies CSV-bestand nr. ' num2str(i)]);
    ke{i} = KalmanExperiment.createfromQRC45();
end

% 3. Maak 3 figuren (1 per toestand) in zwart-wit met verschillende lijnstijlen
lijnstijl = {'-', '--', ':', '-.'};
namen = {'State 1: x [m]', 'State 2: \theta [rad]', 'State 3: \xi_3 [m/s]'};

for s = 1:3
    figure; hold on; grid on;
    for i = 1:n_exp
        t = ke{i}.t - ke{i}.t(1);        % tijd laten starten op 0 s
        plot(t, ke{i}.x(s, :), 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 1.4, ...
             'DisplayName', ['Run ' num2str(i)]);
    end
    xlabel('Time [s]');
    ylabel(namen{s});
    legend('Location', 'best');
end