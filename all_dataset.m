%% ==========================================================
% Load Real Xsens Dataset
%% ==========================================================

clear;
clc;
close all;

%% ==========================================================
% Dataset Selection
%% ==========================================================

datasetRoot = fullfile(pwd,'dataset');

fprintf('\nAvailable Subjects:\n');

subjectFolders = dir(datasetRoot);
subjectFolders = subjectFolders([subjectFolders.isdir]);
subjectFolders = subjectFolders(~ismember({subjectFolders.name},{'.','..'}));

for i = 1:length(subjectFolders)
    fprintf('%2d : %s\n', i, subjectFolders(i).name);
end

subjectIdx = input('Select subject number: ');

subjectName = subjectFolders(subjectIdx).name;

condition = lower(input( ...
    'Enter condition (gwo/ng/rd/rgs): ', ...
    's'));
%% ==========================================================
% Build CSV Path
%% ==========================================================

csvFile = fullfile( ...
    datasetRoot,...
    subjectName,...
    sprintf('xsens_imu_data_%s_%s.csv', ...
    subjectName,...
    condition));

if ~isfile(csvFile)

    fprintf('%s', csvFile);
    error( ...
        'CSV file not found:\n%s', ...
        csvFile);

end

fprintf('\nLoading:\n%s\n\n', csvFile);

%% ==========================================================
% Read CSV
%% ==========================================================

tbl = readtable(csvFile);

%% ==========================================================
% Time Vector
%% ==========================================================

time = tbl.time_s_;

%% ==========================================================
% Sampling Frequency
%% ==========================================================

dt = mean(diff(time));

fs = round(1/dt);

fprintf('Detected Sampling Frequency = %.2f Hz\n', fs);

%% ==========================================================
% Number of Samples
%% ==========================================================

N_total = height(tbl);

fprintf('Total Samples = %d\n', N_total);

%% ==========================================================
% N-Pose Calibration Samples
%% ==========================================================

N_calib = 500;

%% ==========================================================
% Create Data Structure
%% ==========================================================

imu_data = struct();

%% ==========================================================
% Sternum
%% ==========================================================

imu_data.sternum = [ ...
    tbl.XSens_Sternum_QW,...
    tbl.XSens_Sternum_QX,...
    tbl.XSens_Sternum_QY,...
    tbl.XSens_Sternum_QZ];

%% ==========================================================
% Pelvis
%% ==========================================================

imu_data.pelvis = [ ...
    tbl.XSens_Pelvis_QW,...
    tbl.XSens_Pelvis_QX,...
    tbl.XSens_Pelvis_QY,...
    tbl.XSens_Pelvis_QZ];

%% ==========================================================
% Left Leg
%% ==========================================================

imu_data.l_thigh = [ ...
    tbl.XSens_UpperLeg_Left_QW,...
    tbl.XSens_UpperLeg_Left_QX,...
    tbl.XSens_UpperLeg_Left_QY,...
    tbl.XSens_UpperLeg_Left_QZ];

imu_data.l_shank = [ ...
    tbl.XSens_LowerLeg_Left_QW,...
    tbl.XSens_LowerLeg_Left_QX,...
    tbl.XSens_LowerLeg_Left_QY,...
    tbl.XSens_LowerLeg_Left_QZ];

imu_data.l_foot = [ ...
    tbl.XSens_Foot_Left_QW,...
    tbl.XSens_Foot_Left_QX,...
    tbl.XSens_Foot_Left_QY,...
    tbl.XSens_Foot_Left_QZ];

%% ==========================================================
% Right Leg
%% ==========================================================

imu_data.r_thigh = [ ...
    tbl.XSens_UpperLeg_Right_QW,...
    tbl.XSens_UpperLeg_Right_QX,...
    tbl.XSens_UpperLeg_Right_QY,...
    tbl.XSens_UpperLeg_Right_QZ];

imu_data.r_shank = [ ...
    tbl.XSens_LowerLeg_Right_QW,...
    tbl.XSens_LowerLeg_Right_QX,...
    tbl.XSens_LowerLeg_Right_QY,...
    tbl.XSens_LowerLeg_Right_QZ];

imu_data.r_foot = [ ...
    tbl.XSens_Foot_Right_QW,...
    tbl.XSens_Foot_Right_QX,...
    tbl.XSens_Foot_Right_QY,...
    tbl.XSens_Foot_Right_QZ];

%% ==========================================================
% Right Hand
%% ==========================================================

imu_data.r_hand = [ ...
    tbl.XSens_Hand_Right_QW,...
    tbl.XSens_Hand_Right_QX,...
    tbl.XSens_Hand_Right_QY,...
    tbl.XSens_Hand_Right_QZ];

%% ==========================================================
% Dataset Summary
%% ==========================================================

disp('Loaded Sensors');

disp(fieldnames(imu_data));

fprintf('Calibration Samples = %d\n', N_calib);
fprintf('Total Samples       = %d\n', N_total);
fprintf('Sampling Frequency  = %.2f Hz\n', fs);

%% ==========================================================
% Run Analysis
%% ==========================================================

disp('Starting GAIT Automatic Scoring System...');

analyzer = GAIT_TS_Analyzer2(imu_data, fs);

analyzer = analyzer.run_full_analysis(N_calib);

%% ==========================================================
% Plot Left Knee Angle

figure('Position',[100 100 900 400]);

subplot(1,2,1)

raw_knee = analyzer.calc_relative_angle( ...
    analyzer.RawData.l_thigh,...
    analyzer.RawData.l_shank);

plot(analyzer.TimeVector,...
     raw_knee(:,1),...
     'LineWidth',1.5);

title('Raw Left Knee Flexion');
xlabel('Time (s)');
ylabel('Angle (deg)');
grid on;

subplot(1,2,2)

plot(analyzer.TimeVector,...
     analyzer.Kinematics.L_Knee(:,1),...
     'r',...
     'LineWidth',1.5);

title('Calibrated Left Knee Flexion');
xlabel('Time (s)');
ylabel('Angle (deg)');
grid on;

%% ==========================================================
% Generate Clinical Report
%% ==========================================================

analyzer.generate_report();
