clear;
clc;

addpath(genpath('D:\internship\GAIT_PROJECT\toolboxes\bvh-matlab-master'));

filename = 'D:\internship\GAIT_PROJECT\bvh_output\walk.bvh';

[motion, skeleton] = loadbvh(filename);

disp('=== MOTION ===');
disp(size(motion));

disp('=== SKELETON ===');
disp(skeleton);

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
