%% 1. Prepare Simulated Data (13 IMUs, Including Calibration and Dynamic Phases)

fs = 100; % 100 Hz
T_calib = 5; % 5-second static calibration period
T_walk = 10; % 10-second walking period

N_calib = T_calib * fs;
N_walk = T_walk * fs;
N_total = N_calib + N_walk;

t = (0:N_total-1)' / fs;

% Create initial quaternions with small physical mounting errors
% (simulating real-world sensor placement)
q_noise = [0.99, 0.1, 0.05, 0.0];
q_noise = q_noise / norm(q_noise);

dummy_quat = repmat(q_noise, N_total, 1);

imu_data = struct();

% Fill orientation data for all sensors
sensors = {'sternum', 'pelvis', ...
           'l_upper_arm', 'l_forearm', ...
           'l_thigh', 'l_shank', 'l_foot', ...
           'r_upper_arm', 'r_forearm', ...
           'r_thigh', 'r_shank', 'r_foot'};

for i = 1:length(sensors)
    imu_data.(sensors{i}) = dummy_quat;
end

% Simulate pelvis acceleration
% Used for Item 7 (Weight Shift) via ZUPT-based double integration
imu_data.pelvis_accel = ...
    [zeros(N_total,1), ...
     0.5*sin(2*pi*1*t), ...
     9.81*ones(N_total,1)];

% Simulated motion:
% First 5 seconds = stationary
% Last 10 seconds = left knee flexion

angle_flex = zeros(N_total,1);

angle_flex(N_calib+1:end) = ...
    45 * sin(2*pi*1*t(N_calib+1:end)); % Dynamic phase oscillation

q_flex = eul2quat( ...
    [deg2rad(angle_flex), zeros(N_total,2)], ...
    'XYZ');

% Combine initial mounting error with dynamic motion
imu_data.l_shank = quatmultiply(dummy_quat, q_flex);

%% 2. Initialize and Run Analysis

disp('Starting GAIT Automatic Scoring System...');

% analyzer = GAIT_TS_Analyzer(imu_data, fs);
analyzer = GAIT_TS_Analyzer_9IMU(imu_data, fs);

% Run complete analysis
% Pass N_calib to indicate that the first 5 seconds
% are the calibration interval

analyzer = analyzer.run_full_analysis(N_calib);

%% 3. View Results and Generate Report

% Plot left knee angle before and after calibration
% to verify the effectiveness of static calibration

figure('Position', [100 100 800 400]);

subplot(1,2,1);

raw_knee = analyzer.calc_relative_angle( ...
    analyzer.RawData.l_thigh, ...
    analyzer.RawData.l_shank);

plot(analyzer.TimeVector, raw_knee(:,1));

title('Raw Left Knee Angle (Uncalibrated)');
xlabel('Time (s)');
ylabel('Angle (deg)');
grid on;

subplot(1,2,2);

plot(analyzer.TimeVector, ...
     analyzer.Kinematics.L_Knee(:,1), ...
     'r');

title('Calibrated Left Knee Angle');
xlabel('Time (s)');
ylabel('Angle (deg)');
grid on;

% Generate automated assessment report

analyzer.generate_report();

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
