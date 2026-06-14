function export_gait_to_bvh(analyzer, output_bvh_path)
% EXPORT_GAIT_TO_BVH
%
% Export GAIT_TS_Analyzer kinematics to BVH format.
%
% INPUTS:
%   analyzer         : analyzed GAIT_TS_Analyzer object
%   output_bvh_path  : output BVH filename
%
% Example:
%
% export_gait_to_bvh(analyzer, 'patient_walk.bvh');

fprintf('\n');
fprintf('=====================================\n');
fprintf(' GAIT -> BVH Export\n');
fprintf('=====================================\n');

%% ------------------------------------------------------------
% Number of frames
%% ------------------------------------------------------------

numFrames = size(analyzer.Kinematics.Pelvis,1);

fprintf('Frames detected: %d\n', numFrames);

%% ------------------------------------------------------------
% Build Skeleton Structure
%% ------------------------------------------------------------

skel = struct();
skel.tree = struct([]);

%% ============================================================
% ROOT : Hips
%% ============================================================

skel.tree(1).name = 'Hips';

skel.tree(1).offset = [0 0 0];

skel.tree(1).children = [2 3 6];

skel.tree(1).channels = { ...
    'Xposition' ...
    'Yposition' ...
    'Zposition' ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(1).posInd = [1 2 3];

skel.tree(1).rotInd = [4 5 6];

%% ============================================================
% Spine
%% ============================================================

skel.tree(2).name = 'Spine';

skel.tree(2).offset = [0 80 0];

skel.tree(2).children = [];

skel.tree(2).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(2).posInd = [];

skel.tree(2).rotInd = [7 8 9];

%% ============================================================
% Left Hip
%% ============================================================

skel.tree(3).name = 'LeftUpLeg';

skel.tree(3).offset = [-10 -5 0];

skel.tree(3).children = 4;

skel.tree(3).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(3).posInd = [];

skel.tree(3).rotInd = [10 11 12];

%% ============================================================
% Left Knee
%% ============================================================

skel.tree(4).name = 'LeftLeg';

skel.tree(4).offset = [0 -40 0];

skel.tree(4).children = 5;

skel.tree(4).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(4).posInd = [];

skel.tree(4).rotInd = [13 14 15];

%% ============================================================
% Left Ankle
%% ============================================================

skel.tree(5).name = 'LeftFoot';

skel.tree(5).offset = [0 -40 0];

skel.tree(5).children = [];

skel.tree(5).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(5).posInd = [];

skel.tree(5).rotInd = [16 17 18];

%% ============================================================
% Right Hip
%% ============================================================

skel.tree(6).name = 'RightUpLeg';

skel.tree(6).offset = [10 -5 0];

skel.tree(6).children = 7;

skel.tree(6).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(6).posInd = [];

skel.tree(6).rotInd = [19 20 21];

%% ============================================================
% Right Knee
%% ============================================================

skel.tree(7).name = 'RightLeg';

skel.tree(7).offset = [0 -40 0];

skel.tree(7).children = 8;

skel.tree(7).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(7).posInd = [];

skel.tree(7).rotInd = [22 23 24];

%% ============================================================
% Right Ankle
%% ============================================================

skel.tree(8).name = 'RightFoot';

skel.tree(8).offset = [0 -40 0];

skel.tree(8).children = [];

skel.tree(8).channels = { ...
    'Xrotation' ...
    'Yrotation' ...
    'Zrotation'};

skel.tree(8).posInd = [];

skel.tree(8).rotInd = [25 26 27];

%% ------------------------------------------------------------
% Create Motion Channel Matrix
%% ------------------------------------------------------------

channels = zeros(numFrames,27);

%% ------------------------------------------------------------
% Root Position
%% ------------------------------------------------------------

channels(:,1) = (0:numFrames-1)' * 5.0;
channels(:,2) = sin((0:numFrames-1)'/10) * 20;  % Add vertical bounce;
channels(:,3) = 0;

%% ------------------------------------------------------------
% Root Rotation (Pelvis)
%% ------------------------------------------------------------

channels(:,4:6) = analyzer.Kinematics.Pelvis;

%% ------------------------------------------------------------
% Spine
%% ------------------------------------------------------------

channels(:,7:9) = analyzer.Kinematics.Trunk;

%% ------------------------------------------------------------
% Left Leg
%% ------------------------------------------------------------

channels(:,10:12) = analyzer.Kinematics.L_Hip;

channels(:,13:15) = analyzer.Kinematics.L_Knee;

channels(:,16:18) = analyzer.Kinematics.L_Ankle;

%% ------------------------------------------------------------
% Right Leg
%% ------------------------------------------------------------

channels(:,19:21) = analyzer.Kinematics.R_Hip;

channels(:,22:24) = analyzer.Kinematics.R_Knee;

channels(:,25:27) = analyzer.Kinematics.R_Ankle;

%% ------------------------------------------------------------
% Frame Time
%% ------------------------------------------------------------

frameLength = 1 / analyzer.Fs;

fprintf('Frame time: %.5f sec\n', frameLength);

%% ------------------------------------------------------------
% Export
%% ------------------------------------------------------------

fprintf('Writing BVH file...\n');

bvhWriteFile( ...
    output_bvh_path, ...
    skel, ...
    channels, ...
    frameLength);

fprintf('\n');
fprintf('BVH export completed successfully.\n');
fprintf('Output file:\n');
fprintf('%s\n', output_bvh_path);
fprintf('\n');

end