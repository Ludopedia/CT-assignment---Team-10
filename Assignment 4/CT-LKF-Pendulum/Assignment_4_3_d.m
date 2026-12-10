%% QUESTION 3(d) - Onzekerheid (95% band) MET en ZONDER wielencoders
clear; clc; close all;

% --- DEEL 1: MET wielencoders ---
R = diag([1e-6, 1e-5]);
disp('Kies het CSV-bestand MET wielencoders');
ke_met = KalmanExperiment.createfromQRC45();

% Plot meting + 95% band EN schatting + 95% band op dezelfde figuur
figure;
subplot(2,1,1);
ke_met.plotmeasurements(1, 0.95); hold on;
ke_met.plotstates(1, 0.95);
ylabel('x [m]'); title('Met wielencoder: positie x');

subplot(2,1,2);
ke_met.plotmeasurements(2, 0.95); hold on;
ke_met.plotstates(2, 0.95);
ylabel('\theta [rad]'); xlabel('Time [s]'); title('Met wielencoder: hoek \theta');

% --- DEEL 2: ZONDER wielencoders ---
% Alleen y2 (theta) wordt nog echt gebruikt -> R = [1e-5 0; 0 0] voor de parser
R = diag([1e-5, 0]);
disp('Kies het CSV-bestand ZONDER wielencoders');
ke_zonder = KalmanExperiment.createfromQRC45();

% Plot elke toestand (1, 2 en 3) met zijn 95% onzekerheidsband
ke_zonder.plotstates(1:3, 0.95);