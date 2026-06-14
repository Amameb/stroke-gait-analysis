function export_gait_to_bvh(analyzer, template_bvh_path, output_bvh_path)
    % export_gait_to_bvh:
    % Export gait kinematic angles calculated by the GAIT system
    % into a BVH file that can be imported into Unity.
    %
    % Input Parameters:
    %   analyzer
    %       GAIT_TS_Analyzer object that has already completed
    %       run_full_analysis().
    %
    %   template_bvh_path
    %       Path to a template BVH file used as the skeleton
    %       and hierarchy reference.
    %
    %   output_bvh_path
    %       Output BVH filename.

    fprintf('Reading BVH template: %s...\n', template_bvh_path);

    % 1. Read the template BVH using the mocap toolbox
    [skel, channels, frameLength] = bvhReadFile(template_bvh_path);

    % Determine total number of frames from IMU data length
    num_frames = length(analyzer.TimeVector);

    % Number of BVH motion channels
    num_channels = size(channels, 2);

    % Create a new empty motion channel matrix
    new_channels = zeros(num_frames, num_channels);

    % 2. Mapping table:
    % Left side  = Joint names inside the BVH template
    % Right side = Variable names inside analyzer.Kinematics
    %
    % Modify these names according to your BVH template.
    joint_mapping = containers.Map( ...
        {'Hips', 'Spine', 'LeftUpLeg', 'LeftLeg', 'LeftFoot', ...
         'RightUpLeg', 'RightLeg', 'RightFoot'}, ...
        {'Pelvis', 'Trunk', 'L_Hip', 'L_Knee', 'L_Ankle', ...
         'R_Hip', 'R_Knee', 'R_Ankle'} ...
    );

    fprintf('Mapping kinematic data to BVH skeleton joints...\n');

    % 3. Traverse the skeleton tree and fill BVH channels
    for i = 1:length(skel.tree)

        joint_name = skel.tree(i).name;

        % Get rotation channel indices for this joint
        idx_start = skel.tree(i).rotInd(1);
        idx_end   = skel.tree(i).rotInd(end);

        % Handle root joint translation channels
        % Usually the root joint is Hips/Pelvis.
        if ~isempty(skel.tree(i).posInd)

            pos_idx = skel.tree(i).posInd;

            % Keep character stationary:
            % X = 0
            % Z = 0
            %
            % Preserve original template height in Y
            % to prevent the character from sinking below the floor.
            new_channels(:, pos_idx(1)) = 0;
            new_channels(:, pos_idx(2)) = channels(1, pos_idx(2));
            new_channels(:, pos_idx(3)) = 0;

        end

        % Write Euler rotation angles
        if isKey(joint_mapping, joint_name)

            % Retrieve the calculated Euler angle matrix (N x 3)
            matlab_var = joint_mapping(joint_name);

            euler_data = analyzer.Kinematics.(matlab_var);

            % BVH often expects rotation order such as:
            % Z-X-Y or Y-X-Z
            %
            % Verify the template's rotation order.
            %
            % Here we assume:
            %   euler_data(:,1)
            %   euler_data(:,2)
            %   euler_data(:,3)
            %
            % already match the BVH channel order.
            %
            % If the avatar appears twisted in Unity,
            % reorder the columns, for example:
            %
            % euler_data(:, [3 1 2])
            %
            new_channels(:, idx_start:idx_end) = euler_data;

        end
    end

    % 4. Update frame time using the analyzer sampling rate
    frameLength = 1 / analyzer.Fs;

    % 5. Export BVH file
    fprintf('Exporting BVH file to: %s...\n', output_bvh_path);

    bvhWriteFile( ...
        output_bvh_path, ...
        skel, ...
        new_channels, ...
        frameLength);

    fprintf('✅ BVH export completed successfully!\n');
    fprintf('You can now import the BVH file into Unity and play the animation.\n');

end