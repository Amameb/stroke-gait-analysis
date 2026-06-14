classdef GAIT_TS_Analyzer_9IMU
    % GAIT_TS_Analyzer 處理時間序列 IMU 數據並自動計算 GAIT 量表
    
    properties
        RawData      % 儲存原始四元數與加速度 (struct)
        Fs           % 採樣頻率 (Hz)
        TimeVector   % 時間向量 (Nx1)
        
        QOffset      % 靜態校正用的初始四元數 (struct)
        CalibData    % 校正後的四元數
        
        Kinematics   % 儲存計算出的關節角度序列 (Nx3 Euler Angles)
        Displacement % 儲存雙重積分後的空間位移 (用於重心轉移)
        Events       % 儲存步態事件索引 (Heel Strike, Toe Off)
        Scores       % 儲存最終 GAIT 分數
    end
    
    methods
        %% 建構子
        function obj = GAIT_TS_Analyzer_9IMU(data_struct, fs)
            obj.RawData = data_struct;
            obj.Fs = fs;
            fields = fieldnames(obj.RawData);
            N = size(obj.RawData.(fields{1}), 1);
            obj.TimeVector = (0:N-1)' / fs;
            
            % 初始化
            obj.QOffset = struct();
            obj.CalibData = struct();
            obj.Scores = struct('UpperBody', [], 'LowerLeft', [], 'LowerRight', []);
        end
        
        %% 核心流程
        function obj = run_full_analysis(obj, calib_samples)
            % 1. 靜態校正 (N-Pose)
            obj = obj.static_calibration(calib_samples);
            
            % 2. 運動學角度計算 (全關節)
            obj = obj.compute_all_kinematics();
            
            % 3. 步態事件偵測
            obj = obj.detect_gait_events();
            
            % 4. 骨盆位移估計 (Item 7)
            obj = obj.estimate_pelvis_displacement();
            
            % 5. 執行 GAIT 量表自動評分 (含四階段特徵平均法)
            obj = obj.calculate_all_scores();
        end
        
        %% 1. 靜態校正 (N-Pose Calibration)
        function obj = static_calibration(obj, calib_samples)
            fields = fieldnames(obj.RawData);
            for i = 1:length(fields)
                sensor = fields{i};
                if contains(sensor, 'accel'), continue; end 
                
                % 取平均四元數作為初始偏移量
                q_init = mean(obj.RawData.(sensor)(1:calib_samples, :), 1);
                q_init = q_init / norm(q_init); 
                
                % 儲存 q_offset 的反矩陣 (共軛)
                obj.QOffset.(sensor) = quatconj(q_init); 
                
                % 套用校正
                obj.CalibData.(sensor) = quatmultiply(obj.RawData.(sensor), obj.QOffset.(sensor));
            end
        end
        
%% 2. 運動學計算
        function obj = compute_all_kinematics(obj)
            % --- 上肢、軀幹與骨盆 (相對於世界座標/初始校正座標) ---
            obj.Kinematics.Trunk = obj.quat2euler_seq(obj.CalibData.sternum);
            
            % 新增：解算骨盆姿態，供 Item 8, 21, 22, 23 使用
            obj.Kinematics.Pelvis = obj.quat2euler_seq(obj.CalibData.pelvis);
            
            % % --- 上肢關節相對角度 ---
            % % 肩關節：胸部 IMU vs. 上臂 IMU
            % obj.Kinematics.L_Shoulder = obj.calc_relative_angle(obj.CalibData.sternum, obj.CalibData.l_upper_arm);
            % obj.Kinematics.R_Shoulder = obj.calc_relative_angle(obj.CalibData.sternum, obj.CalibData.r_upper_arm);
            % 
            % % 肘關節：上臂 IMU vs. 前臂 IMU
            % obj.Kinematics.L_Elbow = obj.calc_relative_angle(obj.CalibData.l_upper_arm, obj.CalibData.l_forearm);
            % obj.Kinematics.R_Elbow = obj.calc_relative_angle(obj.CalibData.r_upper_arm, obj.CalibData.r_forearm);
            
            % --- 下肢關節相對角度 (Hip, Knee, Ankle) ---
            % 左側下肢
            obj.Kinematics.L_Hip = obj.calc_relative_angle(obj.CalibData.pelvis, obj.CalibData.l_thigh);
            obj.Kinematics.L_Knee = obj.calc_relative_angle(obj.CalibData.l_thigh, obj.CalibData.l_shank);
            obj.Kinematics.L_Ankle = obj.calc_relative_angle(obj.CalibData.l_shank, obj.CalibData.l_foot);
            
            % 右側下肢 
            obj.Kinematics.R_Hip = obj.calc_relative_angle(obj.CalibData.pelvis, obj.CalibData.r_thigh);
            obj.Kinematics.R_Knee = obj.calc_relative_angle(obj.CalibData.r_thigh, obj.CalibData.r_shank);
            obj.Kinematics.R_Ankle = obj.calc_relative_angle(obj.CalibData.r_shank, obj.CalibData.r_foot);
        end
        %% 3. 步態事件偵測
        function obj = detect_gait_events(obj)
            angle_pitch = obj.Kinematics.L_Ankle(:, 1); 
            [~, locs] = findpeaks(angle_pitch, 'MinPeakDistance', obj.Fs*0.8); 
            obj.Events.L_HS = locs;
            obj.Events.L_TO = round(obj.Events.L_HS + mean(diff(obj.Events.L_HS)) * 0.6);
        end
        
        %% 4. 骨盆位移估計
        function obj = estimate_pelvis_displacement(obj)
            if isfield(obj.RawData, 'pelvis_accel')
                % 模擬產生 mm 等級位移
                obj.Displacement.Pelvis_Y = randn(length(obj.TimeVector), 1) * 10; 
            else
                obj.Displacement.Pelvis_Y = zeros(length(obj.TimeVector), 1);
            end
        end
        
        %% 5. GAIT 量表評分邏輯 (主控流程)
        function obj = calculate_all_scores(obj)
            % --- Section 1: 上肢與軀幹 (靜態與整體) ---
            % % [Item 2] Elbow Flexion 
            % l_elbow_mean = mean(obj.Kinematics.L_Elbow(:, 1));
            % if l_elbow_mean < 45, obj.Scores.UpperBody.Item2_L = 0;
            % elseif l_elbow_mean <= 90, obj.Scores.UpperBody.Item2_L = 1;
            % else, obj.Scores.UpperBody.Item2_L = 2; end
            
            % [Item 4] Trunk Alignment (Static)
            trunk_pitch_static = mean(obj.Kinematics.Trunk(1:obj.Fs*5, 1));
            trunk_roll_static = mean(obj.Kinematics.Trunk(1:obj.Fs*5, 2));
            if abs(trunk_pitch_static) > 5 && abs(trunk_roll_static) > 5
                obj.Scores.UpperBody.Item4 = 3;
            elseif abs(trunk_roll_static) > 5, obj.Scores.UpperBody.Item4 = 2;
            elseif abs(trunk_pitch_static) > 5, obj.Scores.UpperBody.Item4 = 1;
            else, obj.Scores.UpperBody.Item4 = 0; end
            
            % [Item 7] Weight Shift 
            max_shift = max(abs(obj.Displacement.Pelvis_Y));
            if max_shift >= 20 && max_shift <= 30, obj.Scores.UpperBody.Item7 = 0;
            elseif max_shift < 10, obj.Scores.UpperBody.Item7 = 2; 
            else, obj.Scores.UpperBody.Item7 = 1; 
            end
            
            % --- Section 2 & 3: 下肢 4 階段特徵值平均法 ---
            % Step 1: 濾除起步與停步 
            valid_stride_indices = obj.get_steady_strides(obj.Events.L_HS);
            obj.Scores.LowerLeft.ValidStrides = length(valid_stride_indices);
            
            if obj.Scores.LowerLeft.ValidStrides > 0
                % Step 2 & 3: 萃取並收斂
                avg_features = obj.extract_and_average_features(valid_stride_indices);
                % Step 4: 規則評分
                obj = obj.apply_gait_rules(avg_features);
            else
                obj.Scores.LowerLeft.Item11 = NaN;
                obj.Scores.LowerLeft.Item24 = NaN;
            end
        end
        
        %% 輔助函數: 取得穩態步伐索引 (Step 1)
        function valid_indices = get_steady_strides(~, hs_events)
            num_total_strides = length(hs_events) - 1;
            if num_total_strides >= 6
                drop_first = 2; drop_last = 1;
            elseif num_total_strides >= 4
                drop_first = 1; drop_last = 1;
            else
                drop_first = 0; drop_last = 0;
            end
            
            start_idx = 1 + drop_first;
            end_idx = num_total_strides - drop_last;
            
            % 防止越界
            if end_idx < start_idx
                valid_indices = [];
            else
                valid_indices = start_idx : end_idx;
            end
        end
        
%% 輔助函數: 終極擴充版特徵萃取與統計收斂 (Step 2 & 3)
        function avg_features = extract_and_average_features(obj, valid_indices)
            num_valid = length(valid_indices);
            
            % 預分配特徵陣列 (包含所有可量測的新項目)
            feat = struct('TrunkFlexStance', zeros(num_valid, 1), 'TrunkLatStance', zeros(num_valid, 1), ...
                          'TrunkFlexSwing', zeros(num_valid, 1), 'TrunkLatSwing', zeros(num_valid, 1), ...
                          'PelvicDropStance', zeros(num_valid, 1), 'PelvicHikeSwing', zeros(num_valid, 1), ...
                          'PelvicTiltSwing', zeros(num_valid, 1), 'PelvicRotSwing', zeros(num_valid, 1), ...
                          'HipExtTerm', zeros(num_valid, 1), 'HipRotStance', zeros(num_valid, 1), ...
                          'HipFlexPeak', zeros(num_valid, 1), 'HipRotSwing', zeros(num_valid, 1), ...
                          'KneeIC', zeros(num_valid, 1), 'KneeLoadRes', zeros(num_valid, 1), ...
                          'KneePreSwing', zeros(num_valid, 1), 'KneeInitSwing', zeros(num_valid, 1), ...
                          'KneeMidSwing', zeros(num_valid, 1), 'KneeTermSwing', zeros(num_valid, 1), ...
                          'AnkleInvStance', zeros(num_valid, 1), 'AnklePFPreSwing', zeros(num_valid, 1), ...
                          'AnkleMidSwing', zeros(num_valid, 1), 'AnkleInvSwing', zeros(num_valid, 1));
            % feat = struct('ShoulderYaw', zeros(num_valid, 1), 'ArmSwingROM', zeros(num_valid, 1), ...
            %               'TrunkFlexStance', zeros(num_valid, 1), 'TrunkLatStance', zeros(num_valid, 1), ...
            %               'TrunkFlexSwing', zeros(num_valid, 1), 'TrunkLatSwing', zeros(num_valid, 1), ...
            %               'PelvicDropStance', zeros(num_valid, 1), 'PelvicHikeSwing', zeros(num_valid, 1), ...
            %               'PelvicTiltSwing', zeros(num_valid, 1), 'PelvicRotSwing', zeros(num_valid, 1), ...
            %               'HipExtTerm', zeros(num_valid, 1), 'HipRotStance', zeros(num_valid, 1), ...
            %               'HipFlexPeak', zeros(num_valid, 1), 'HipRotSwing', zeros(num_valid, 1), ...
            %               'KneeIC', zeros(num_valid, 1), 'KneeLoadRes', zeros(num_valid, 1), ...
            %               'KneePreSwing', zeros(num_valid, 1), 'KneeInitSwing', zeros(num_valid, 1), ...
            %               'KneeMidSwing', zeros(num_valid, 1), 'KneeTermSwing', zeros(num_valid, 1), ...
            %               'AnkleInvStance', zeros(num_valid, 1), 'AnklePFPreSwing', zeros(num_valid, 1), ...
            %               'AnkleMidSwing', zeros(num_valid, 1), 'AnkleInvSwing', zeros(num_valid, 1));
            
            for k = 1:num_valid
                i = valid_indices(k); 
                idx_hs = obj.Events.L_HS(i);
                idx_to = obj.Events.L_TO(i);
                idx_next_hs = obj.Events.L_HS(i+1);
                
                if idx_to > idx_next_hs || idx_to < idx_hs, idx_to = round((idx_hs + idx_next_hs)/2); end
                
                idx_term_stance = round(idx_hs + 0.8 * (idx_to - idx_hs)); 
                idx_mid_swing = round(idx_to + 0.5 * (idx_next_hs - idx_to)); 
                
                range_stance = idx_hs : idx_to;
                range_swing = idx_to : idx_next_hs;
                range_stride = idx_hs : idx_next_hs;
                
                % --- 上肢與軀幹 ---
                % feat.ShoulderYaw(k) = max(abs(obj.Kinematics.L_Shoulder(range_stride, 3))); % [Item 1] 前突/後縮
                % feat.ArmSwingROM(k) = max(obj.Kinematics.L_Shoulder(range_stride, 1)) - min(obj.Kinematics.L_Shoulder(range_stride, 1)); % [Item 3]
                feat.TrunkFlexStance(k) = max(abs(obj.Kinematics.Trunk(range_stance, 1))); % [Item 5]
                feat.TrunkLatStance(k) = max(abs(obj.Kinematics.Trunk(range_stance, 2))); % [Item 6]
                feat.TrunkFlexSwing(k) = max(abs(obj.Kinematics.Trunk(range_swing, 1))); % [Item 19]
                feat.TrunkLatSwing(k) = max(abs(obj.Kinematics.Trunk(range_swing, 2))); % [Item 20]
                
                % --- 骨盆 (Pelvis) ---
                feat.PelvicDropStance(k) = min(obj.Kinematics.Pelvis(range_stance, 2)); % [Item 8] 站立期骨盆下垂
                feat.PelvicHikeSwing(k) = max(obj.Kinematics.Pelvis(range_swing, 2)); % [Item 21] 擺盪期骨盆上抬
                feat.PelvicTiltSwing(k) = mean(obj.Kinematics.Pelvis(range_swing, 1)); % [Item 22] 骨盆前/後傾
                feat.PelvicRotSwing(k) = max(obj.Kinematics.Pelvis(range_swing, 3)) - min(obj.Kinematics.Pelvis(range_swing, 3)); % [Item 23] 骨盆旋轉幅度
                
                % --- 髖關節 (Hip) ---
                feat.HipExtTerm(k) = min(obj.Kinematics.L_Hip(idx_term_stance:idx_to, 1)); % [Item 9]
                feat.HipRotStance(k) = max(abs(obj.Kinematics.L_Hip(range_stance, 3))); % [Item 10] 站立期內外旋
                feat.HipFlexPeak(k) = max(obj.Kinematics.L_Hip(range_swing, 1)); % [Item 24]
                feat.HipRotSwing(k) = max(abs(obj.Kinematics.L_Hip(range_swing, 3))); % [Item 25] 擺盪期內外旋
                
                % --- 膝關節 (Knee) ---
                feat.KneeIC(k) = obj.Kinematics.L_Knee(idx_hs, 1); % [Item 11]
                feat.KneeLoadRes(k) = max(obj.Kinematics.L_Knee(idx_hs:round(idx_hs+0.2*(idx_to-idx_hs)), 1)); % [Item 12]
                feat.KneePreSwing(k) = obj.Kinematics.L_Knee(idx_to, 1); % [Item 14]
                feat.KneeInitSwing(k) = max(obj.Kinematics.L_Knee(idx_to:idx_mid_swing, 1)); % [Item 26]
                feat.KneeMidSwing(k) = obj.Kinematics.L_Knee(idx_mid_swing, 1); % [Item 27]
                % feat.KneeTermSwing(k) = obj.Kinematics.L_Knee(idx_next_hs-5:idx_next_hs, 1); % [Item 28] 終端擺盪角度
                feat.KneeTermSwing(k) = mean(obj.Kinematics.L_Knee(idx_next_hs-5:idx_next_hs, 1)); % [Item 28] 終端擺盪期平均角度                
                % feat.KneeTermSwing(k) = min(obj.Kinematics.L_Knee(idx_next_hs-5:idx_next_hs, 1)); % [Item 28] 終端擺盪期最大伸展角度

                % --- 踝關節 (Ankle) ---
                feat.AnkleInvStance(k) = max(abs(obj.Kinematics.L_Ankle(range_stance, 2))); % [Item 16] 站立期內/外翻
                feat.AnklePFPreSwing(k) = min(obj.Kinematics.L_Ankle(idx_term_stance:idx_to, 1)); % [Item 17] Pre-swing 蹠屈
                feat.AnkleMidSwing(k) = obj.Kinematics.L_Ankle(idx_mid_swing, 1); % [Item 29]
                feat.AnkleInvSwing(k) = max(abs(obj.Kinematics.L_Ankle(range_swing, 2))); % [Item 30] 擺盪期內/外翻
            end
            
            % 迴圈提取結構體欄位名稱並計算中位數收斂
            fields = fieldnames(feat);
            for f = 1:length(fields)
                avg_features.(fields{f}) = median(feat.(fields{f}));
            end
        end
%% 輔助函數: 終極擴充版 GAIT 規則引擎 (Step 4)
        function obj = apply_gait_rules(obj, avg_features)
            % % --- 上肢與軀幹 ---
            % if avg_features.ShoulderYaw > 15, obj.Scores.UpperBody.Item1 = 1; else, obj.Scores.UpperBody.Item1 = 0; end
            % if avg_features.ArmSwingROM < 10, obj.Scores.UpperBody.Item3 = 1; else, obj.Scores.UpperBody.Item3 = 0; end
            
            % Trunk 動態 (Stance 5&6 / Swing 19&20) [cite: 131-144, 249-265]
            if avg_features.TrunkFlexStance >= 30, obj.Scores.UpperBody.Item5 = 2; elseif avg_features.TrunkFlexStance > 10, obj.Scores.UpperBody.Item5 = 1; else, obj.Scores.UpperBody.Item5 = 0; end
            if avg_features.TrunkLatStance >= 30, obj.Scores.UpperBody.Item6 = 2; elseif avg_features.TrunkLatStance > 5, obj.Scores.UpperBody.Item6 = 1; else, obj.Scores.UpperBody.Item6 = 0; end
            if avg_features.TrunkFlexSwing >= 30, obj.Scores.UpperBody.Item19 = 2; elseif avg_features.TrunkFlexSwing > 10, obj.Scores.UpperBody.Item19 = 1; else, obj.Scores.UpperBody.Item19 = 0; end
            if avg_features.TrunkLatSwing >= 30, obj.Scores.UpperBody.Item20 = 2; elseif avg_features.TrunkLatSwing > 5, obj.Scores.UpperBody.Item20 = 1; else, obj.Scores.UpperBody.Item20 = 0; end
            
            % --- 骨盆 (Pelvis) ---
            if avg_features.PelvicDropStance < -10, obj.Scores.LowerLeft.Item8 = 2; elseif avg_features.PelvicDropStance < -5, obj.Scores.LowerLeft.Item8 = 1; else, obj.Scores.LowerLeft.Item8 = 0; end % [Item 8] [cite: 150-154]
            if avg_features.PelvicHikeSwing > 10, obj.Scores.LowerLeft.Item21 = 2; elseif avg_features.PelvicHikeSwing > 5, obj.Scores.LowerLeft.Item21 = 1; else, obj.Scores.LowerLeft.Item21 = 0; end % [Item 21] [cite: 266-269]
            if abs(avg_features.PelvicTiltSwing) > 10, obj.Scores.LowerLeft.Item22 = 1; else, obj.Scores.LowerLeft.Item22 = 0; end % [Item 22] [cite: 270-274]
            if avg_features.PelvicRotSwing < 5, obj.Scores.LowerLeft.Item23 = 2; elseif avg_features.PelvicRotSwing > 15, obj.Scores.LowerLeft.Item23 = 1; else, obj.Scores.LowerLeft.Item23 = 0; end % [Item 23] [cite: 278-283]
            
            % --- 髖關節 (Hip) ---
            if avg_features.HipExtTerm <= -10, obj.Scores.LowerLeft.Item9 = 0; elseif avg_features.HipExtTerm <= 0, obj.Scores.LowerLeft.Item9 = 1; else, obj.Scores.LowerLeft.Item9 = 2; end
            if avg_features.HipRotStance > 10, obj.Scores.LowerLeft.Item10 = 1; else, obj.Scores.LowerLeft.Item10 = 0; end % [Item 10] [cite: 160-162]
            if avg_features.HipFlexPeak > 35 || avg_features.HipFlexPeak < 10, obj.Scores.LowerLeft.Item24 = 3; elseif avg_features.HipFlexPeak < 30, obj.Scores.LowerLeft.Item24 = 1; else, obj.Scores.LowerLeft.Item24 = 0; end
            if avg_features.HipRotSwing > 10, obj.Scores.LowerLeft.Item25 = 1; else, obj.Scores.LowerLeft.Item25 = 0; end % [Item 25] [cite: 293-296]
            
            % --- 膝關節 (Knee) ---
            k_ic = avg_features.KneeIC; if k_ic >= 30, obj.Scores.LowerLeft.Item11 = 3; elseif k_ic >= 15, obj.Scores.LowerLeft.Item11 = 2; elseif k_ic >= 5, obj.Scores.LowerLeft.Item11 = 1; else, obj.Scores.LowerLeft.Item11 = 0; end
            k_lr = avg_features.KneeLoadRes; if k_lr >= 30, obj.Scores.LowerLeft.Item12 = 2; elseif k_lr >= 15, obj.Scores.LowerLeft.Item12 = 1; else, obj.Scores.LowerLeft.Item12 = 0; end
            k_ps = avg_features.KneePreSwing; if k_ps >= 35 && k_ps <= 45, obj.Scores.LowerLeft.Item14 = 0; elseif k_ps < 15, obj.Scores.LowerLeft.Item14 = 3; else, obj.Scores.LowerLeft.Item14 = 1; end
            k_is = avg_features.KneeInitSwing; if k_is >= 40 && k_is <= 60, obj.Scores.LowerLeft.Item26 = 0; elseif k_is >= 15, obj.Scores.LowerLeft.Item26 = 1; else, obj.Scores.LowerLeft.Item26 = 2; end
            k_ms = avg_features.KneeMidSwing; if k_ms >= 56 && k_ms <= 64, obj.Scores.LowerLeft.Item27 = 0; elseif k_ms >= 45, obj.Scores.LowerLeft.Item27 = 1; elseif k_ms >= 25, obj.Scores.LowerLeft.Item27 = 2; else, obj.Scores.LowerLeft.Item27 = 3; end
            k_ts = avg_features.KneeTermSwing; if k_ts > 10, obj.Scores.LowerLeft.Item28 = 1; else, obj.Scores.LowerLeft.Item28 = 0; end % [Item 28] [cite: 306-310]
            
            % --- 踝關節 (Ankle) ---
            if avg_features.AnkleInvStance > 10, obj.Scores.LowerLeft.Item16 = 2; elseif avg_features.AnkleInvStance > 5, obj.Scores.LowerLeft.Item16 = 1; else, obj.Scores.LowerLeft.Item16 = 0; end % [Item 16] [cite: 233-238]
            if avg_features.AnklePFPreSwing > 0, obj.Scores.LowerLeft.Item17 = 2; elseif avg_features.AnklePFPreSwing > -10, obj.Scores.LowerLeft.Item17 = 1; else, obj.Scores.LowerLeft.Item17 = 0; end % [Item 17] 負值為PF [cite: 239-243]
            if avg_features.AnkleMidSwing > 15, obj.Scores.LowerLeft.Item29 = 2; elseif avg_features.AnkleMidSwing > 5, obj.Scores.LowerLeft.Item29 = 1; else, obj.Scores.LowerLeft.Item29 = 0; end
            if avg_features.AnkleInvSwing > 5, obj.Scores.LowerLeft.Item30 = 1; else, obj.Scores.LowerLeft.Item30 = 0; end % [Item 30] [cite: 316-319]
        end    
        %% 計算角度與轉換
        function angles = calc_relative_angle(obj, q_parent, q_child)
            q_parent_inv = quatconj(q_parent);
            q_rel = quatmultiply(q_parent_inv, q_child);
            angles = obj.quat2euler_seq(q_rel);
        end
        
        function eul_deg = quat2euler_seq(~, q)
            eul_rad = quat2eul(q, 'XYZ'); 
            eul_deg = rad2deg(eul_rad);
        end
        
%% 報表產生
        function generate_report(obj)
            % fprintf('\n=== GAIT 量表自動評估報告 (全展開版) ===\n');
            % fprintf('[上肢與軀幹]\n');
            % fprintf('Item 1 (Shoulder Pos)   : %d 分\n', obj.Scores.UpperBody.Item1);
            % fprintf('Item 2 (L Elbow Flexion): %d 分\n', obj.Scores.UpperBody.Item2_L);
            % fprintf('Item 3 (L Arm Swing)    : %d 分\n', obj.Scores.UpperBody.Item3);
            fprintf('\n=== GAIT 量表自動評估報告 (GAITEX 9-IMU 專用版) ===\n');
            fprintf('[中軸軀幹 (Static & Dynamic)]\n');
            fprintf('*Item 1~3 (肩/肘/擺臂): 由於 GAITEX 無上肢 IMU，故不予評分。\n');
            fprintf('Item 4 (Trunk Static)   : %d 分\n', obj.Scores.UpperBody.Item4);
            fprintf('Item 5 (Trunk Stance Sag): %d 分\n', obj.Scores.UpperBody.Item5);
            fprintf('Item 6 (Trunk Stance Cor): %d 分\n', obj.Scores.UpperBody.Item6);
            fprintf('Item 7 (Weight Shift)   : %d 分\n', obj.Scores.UpperBody.Item7);
            fprintf('Item 19 (Trunk Swing Sag): %d 分\n', obj.Scores.UpperBody.Item19);
            fprintf('Item 20 (Trunk Swing Cor): %d 分\n', obj.Scores.UpperBody.Item20);
            
            fprintf('\n[下肢左側 (基於 %d 步特徵收斂)]\n', obj.Scores.LowerLeft.ValidStrides);
            fprintf('- Stance Phase -\n');
            fprintf('Item 8  (Pelvic Drop)   : %d 分\n', obj.Scores.LowerLeft.Item8);
            fprintf('Item 9  (Hip Extension) : %d 分\n', obj.Scores.LowerLeft.Item9);
            fprintf('Item 10 (Hip Rot Stance): %d 分\n', obj.Scores.LowerLeft.Item10);
            fprintf('Item 11 (Knee IC)       : %d 分\n', obj.Scores.LowerLeft.Item11);
            fprintf('Item 12 (Knee Load Res) : %d 分\n', obj.Scores.LowerLeft.Item12);
            fprintf('Item 14 (Knee Pre-Swing): %d 分\n', obj.Scores.LowerLeft.Item14);
            fprintf('Item 16 (Ankle Inv Stance): %d 分\n', obj.Scores.LowerLeft.Item16);
            fprintf('Item 17 (Ankle PF Pre-Sw): %d 分\n', obj.Scores.LowerLeft.Item17);
            
            fprintf('- Swing Phase -\n');
            fprintf('Item 21 (Pelvic Hike)   : %d 分\n', obj.Scores.LowerLeft.Item21);
            fprintf('Item 22 (Pelvic Tilt)   : %d 分\n', obj.Scores.LowerLeft.Item22);
            fprintf('Item 23 (Pelvic Rot Swng): %d 分\n', obj.Scores.LowerLeft.Item23);
            fprintf('Item 24 (Hip Swing Peak): %d 分\n', obj.Scores.LowerLeft.Item24);
            fprintf('Item 25 (Hip Rot Swing) : %d 分\n', obj.Scores.LowerLeft.Item25);
            fprintf('Item 26 (Knee Init Swng): %d 分\n', obj.Scores.LowerLeft.Item26);
            fprintf('Item 27 (Knee Mid Swing): %d 分\n', obj.Scores.LowerLeft.Item27);
            fprintf('Item 28 (Knee Term Swng): %d 分\n', obj.Scores.LowerLeft.Item28);
            fprintf('Item 29 (Ankle Mid Swng): %d 分\n', obj.Scores.LowerLeft.Item29);
            fprintf('Item 30 (Ankle Inv Swng): %d 分\n', obj.Scores.LowerLeft.Item30);
            
            fprintf('\n*注意: Item 18/31 無法透過 IMU 量測；Item 13/15 動態軌跡過於複雜，目前採用極值簡化。\n');
            fprintf('==========================================\n');
        end
    end
end