%% ==========================================================
% Load Real Xsens Dataset
%% ==========================================================

clear;
clc;
close all;

%% Read CSV

tbl = readtable('xsens_imu_data_darryl_ng.csv'); %[output:40c5f8d6]

%% Time Vector

time = tbl.time_s_;

%% Sampling Frequency

dt = mean(diff(time));

fs = round(1/dt);

fprintf('Detected Sampling Frequency = %.2f Hz\n', fs); %[output:4c88f6d4]

%% Number of Samples

N_total = height(tbl);

fprintf('Total Samples = %d\n', N_total); %[output:7de37a20]

%% N-Pose Calibration Samples

N_calib = 500;

%% Create Data Structure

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

disp('Loaded Sensors'); %[output:4df48a9f]

disp(fieldnames(imu_data)); %[output:4a9bd053]

fprintf('Calibration Samples = %d\n', N_calib); %[output:2a22a224]
fprintf('Total Samples       = %d\n', N_total); %[output:766c3394]
fprintf('Sampling Frequency  = %.2f Hz\n', fs); %[output:4dc81ade]

%% ==========================================================
%  Run Analysis
% ==========================================================

disp('Starting GAIT Automatic Scoring System...'); %[output:720274a7]

analyzer = GAIT_TS_Analyzer2(imu_data, fs);

analyzer = analyzer.run_full_analysis(N_calib);
export_gait_to_bvh(analyzer, 'patient_walk3.bvh'); % export the kinematic results %[output:5696d51c]


%% ==========================================================
%  Plot Left Knee Angle
% ==========================================================

figure('Position',[100 100 900 400]); %[output:5bbac0ab]

subplot(1,2,1) %[output:5bbac0ab]

raw_knee = analyzer.calc_relative_angle( ...
    analyzer.RawData.l_thigh,...
    analyzer.RawData.l_shank);

plot(analyzer.TimeVector,... %[output:5bbac0ab]
     raw_knee(:,1),... %[output:5bbac0ab]
     'LineWidth',1.5); %[output:5bbac0ab]

title('Raw Left Knee Flexion'); %[output:5bbac0ab]
xlabel('Time (s)'); %[output:5bbac0ab]
ylabel('Angle (deg)'); %[output:5bbac0ab]
grid on; %[output:5bbac0ab]

subplot(1,2,2) %[output:5bbac0ab]

plot(analyzer.TimeVector,... %[output:5bbac0ab]
     analyzer.Kinematics.L_Knee(:,1),... %[output:5bbac0ab]
     'r',... %[output:5bbac0ab]
     'LineWidth',1.5); %[output:5bbac0ab]

title('Calibrated Left Knee Flexion'); %[output:5bbac0ab]
xlabel('Time (s)'); %[output:5bbac0ab]
ylabel('Angle (deg)'); %[output:5bbac0ab]
grid on; %[output:5bbac0ab]

%% ==========================================================
%  Generate Clinical Report
% ==========================================================

analyzer.generate_report(); %[output:2b132b64]


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":26.5}
%---
%[output:40c5f8d6]
%   data: {"dataType":"warning","outputData":{"text":"Warning: Column headers from the file were modified to make them valid MATLAB identifiers before creating variable names for the table. The original column headers are saved in the VariableDescriptions property.\nSet 'VariableNamingRule' to 'preserve' to use the original column headers as table variable names."}}
%---
%[output:4c88f6d4]
%   data: {"dataType":"text","outputData":{"text":"Detected Sampling Frequency = 100.00 Hz\n","truncated":false}}
%---
%[output:7de37a20]
%   data: {"dataType":"text","outputData":{"text":"Total Samples = 26153\n","truncated":false}}
%---
%[output:4df48a9f]
%   data: {"dataType":"text","outputData":{"text":"Loaded Sensors\n","truncated":false}}
%---
%[output:4a9bd053]
%   data: {"dataType":"text","outputData":{"text":"    {'sternum'}\n    {'pelvis' }\n    {'l_thigh'}\n    {'l_shank'}\n    {'l_foot' }\n    {'r_thigh'}\n    {'r_shank'}\n    {'r_foot' }\n    {'r_hand' }\n\n","truncated":false}}
%---
%[output:2a22a224]
%   data: {"dataType":"text","outputData":{"text":"Calibration Samples = 500\n","truncated":false}}
%---
%[output:766c3394]
%   data: {"dataType":"text","outputData":{"text":"Total Samples       = 26153\n","truncated":false}}
%---
%[output:4dc81ade]
%   data: {"dataType":"text","outputData":{"text":"Sampling Frequency  = 100.00 Hz\n","truncated":false}}
%---
%[output:720274a7]
%   data: {"dataType":"text","outputData":{"text":"Starting GAIT Automatic Scoring System...\n","truncated":false}}
%---
%[output:5696d51c]
%   data: {"dataType":"text","outputData":{"text":"AAA--1.493774e+01--BBAAA--3.159955e+01--BBAAA--2.460407e+01--BB","truncated":false}}
%---
%[output:5bbac0ab]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAOoAAABnCAYAAAAOut5IAAAQAElEQVR4AeydDbAV1ZGA+yoRJIqoGII+dVBXMEQS3RBxRbhErDVxSUo2MUENGEMMSkr8J9kovgqmMBCiWKBGLRKJBRqUIIpFViwLggr+rBGxFIsI+h4ggvAEwqI+Jfc7l76cN3dm7szc\/\/eGou\/p6e7Tp6f79Dlnzvy8A\/Ym\/xIPJB6oeQ8cIMm\/xAOJB2reA0mi1nyIEgMTD4gkiZr0gsQDdeCBJFHLF6REc+KBknkgSdSSuTJRlHigfB5IErV8vk00Jx4omQeSRC2ZKxNFiQfK54EkUcvn20Rz+TzQ4TTnEvW1116Tr3zlK3LCCSd4wpIlSyrinPfff1+GDBliADxuo9RFj55PGPu1DvXAte1du3bJRRddZPzi5qmMV3n99debOmpDlLro05jQNjYsXbrU6Ovdu7c4jpPDOaaNe+65R9x10FMs6HmE8aG7LfzIeQPgbn6p7EU3beAHIIytfm3butT3brsrcaz2cT65RC3U8HXXXWc6gS1Hx0CJF8CzZSuNT5kyRZqamvKapdOFCaJdsbGxUVasWCGHHnqozJgxQ77whS\/Y7DxcAz1\/\/vw2POwZOHCgRG2\/jZKQBxs2bJD+\/fubZHbHJ2xsGBx++tOfyvbt20O2Wj0xr3ir\/XT4sJZR5+qrrzZ959hjj5U77rhDDjnkkLDVyyaXl6h0pFWrVsnbb7+dgxEjRsjOnTvl2WefFe2EBB+rbDkbh4cMs3QUR1GvlHDvvfea8+C8GB3dyVOoLRKbOiTpgw8+KKeeemqhKqKdhjbVlyQ6gafyrFmzhA4BHgVOOeUUQcdxxx0nL7zwghk8wAH0E6fLL7\/cxAq92rYdF3B4hWJDnM8\/\/3zTxtWZjku9YcOGUbWmQePNIKX2hzWYmOA\/fImf582bV3BQDqu7GDn6UV6ieik86aSTDHn16tVC0DgBOgUdkoADLDsILklJci5btkzoKE899ZT87Gc\/MyM7iYIzUEYCUC\/u7IIe9KED0PaVTnLRDo7\/\/ve\/L2PGjDGdTjL\/oFEX2cyh739mHvR4JSk82qXUc+H4u9\/9rqxcudIkFKMxQYeOs999910TeOg6SqtvkAH69u0r69at87TpjTfeMCP95s2b5Z\/\/\/GcbGeykDXh79+6Vww47zPCJB52WmDj7lsu0\/\/TTT8vZZ58t3\/nOd0xsaHvQoEFmIMamM844w7TFAI0My2tiBSCrAB1c\/U8fAIcG\/Pa3vxVs4tyxD18ZwyL+uPVq\/IghOOePSmJLDABWMGp\/mHZ15eSVpNTnfBYsWJC7DOIYOu0q0B+gK+Av5VFyrDxK5KEXgoKJiiNIOhR9+ctfljlz5ghOAaAp4BQSl8D169dPXn\/9ddPhunbtKsccc4yIiLAc2717t5lNNm7caJaSPXv2VBWhS2wiICSBVqL9733ve7J161YlFVXOnDnTzIwoueKKK3xnUs7Z9sXLL78sW7ZsMedMwmInOoBUKmUSQeXpxE8++SSsHHz88cfCwMI55ogu5KOPPpKhQ4cKHZ8E4NyxQ8VSqZS89dZbxg78DdBhDzggG27qX3DBBeJum5hcc801ht6pUydVlytfffVVsc8HRiqVEgYGbDjnnHNM4oPDAx555BHhnMABzp3OCh4WSFJia+sl9tjiHrDC6nTLcWmHbdBvvvlmM6CCu+Haa6\/NDfjwqKPnQ9LZcYCPjcqn5Bi6AvLU02OvknPNRs7iQmQEJtsBcGiMMsyiiI4dO9YsJ1kOASw3oBNoyqOPPtosvxhJmR1IWug4mllWaSQ0iQ0vCmAPQEdFHzbceOONZgZYvHixGUzUVmx7+OGH5f777zcdm3agMeDorAbNBuz805\/+lCPdfffdedfnysQv2IIN2iYd89NPPxXVQXvwkUN+7ty5JmG1ferBRw69JPozzzwDGhrQiy\/QTUJiw+OPPy6sglpbW42eO++808RtwoQJsmPHDsFntItdRx55pJF57rnn5LPPPpPbbrvNrApYTTAokIysjhA6+eSTKeRb3\/qWkWHpDc7gQsyxhWOEwCkbGhrk9NNPB5W1a9eaMuwPyUBM1E\/YDI7drBiIJcfow4cMDgBtY\/9jjz0mDIrwvQA9em7wJ02aZOID7gbtc\/gaHD7nw2CC77U9bKRdjrnUwS+UyGMjfNrFRupRH54f5CWqlyBOYMfR3kRB8YABA8yySUeJ559\/Xph1H330UaPmJz\/5iUyePNkk7bnnnmtmUE6Ka11G+MGDB8e6UEcHDXCiDCQMKIxM0JQHXizgUM4dWzkPOqJbJz5Qv5x33nk5NomqAxf+wUYCS4draWkxy0G1FX\/BR04VEEjF3WXnzp2FROb8SRKCzeUIic8K5sADDzRVbr\/9drn11lsNTqJdddVVJl7qq4ceeshsbGHXBx98YOT4YVZlWQyuQPJv27bNHDJbgzAj6\/kwm2IX9OHDh0uXLl1ABRz7qE87hhjxR\/1EwuInABw1ygMvBkgoEh4bOSf1kVun9ll8Da58EpG40le4VMBGSo5ZSbLSo0SeOMPXtqhHfXhegFxeokJktADAqfjiiy+2GWGYquExIxKEqVOnIiZnnnmm6UAsdblGYhRlNmUZxdKle\/fusmjRIgM45qyzzjL1avGHJGXzZPTo0WaAISnYTHLbqtfvSk+lUkKy0JlJVqVTkiwAMxbHa9asocgBvNxBEUgqlTK1sQO\/m4PMD+3SBgDOsnn69OlmlmUpnBEx\/xlIS7WkjLNiMkZU8Ie+SGzp05dddplpmYGApao5sH7c8bZYZUXzElVbY8Sgs2I8I8zVmZ0\/ZhRmUqZq+HQ01vMs1bTeUUcdJVyUf\/LJJ+aalBFFR1NmHxIXIMnjBlGdhW0MKMw+Cn5LHOxlSa52BpUMPszUyLDLyzUqeNASGL5Cjx49zHU414YkBH7ETgayVCplrnfpHM3NzWaZ+Y1vfMMkC0tSdCD34x\/\/GDQUNDU1mX0DhGkT34Mz0PTp0wdUunXrZja57rvvPnP9zCDKrMdIz\/KRAdQIZn7YUV64cKGRyxya\/5zHEUccYXBd+rLawO9cu5LcXPsiwJJ7z549oMJSmv5jDmL+aLy1PdpU4DLMSy2DFBOGF89Ns\/siPqMdZIKWwPBtYK+FiYi4suRV+yhZjR5\/\/PE5f9IfoCvgP\/qZrc+N+yYqgnTuX\/ziF21mFHUASct0zTTutUw4+OCDUWGAGRVd9tKQZQM0I+DxQ3BJRJYINrDLBh1gliOhbL7XKOhWj83sFHIObp7XMYEjeRl0\/JbAdj2W\/yrPIEV72Im9yLGExD8nnniiwGcZyzmoH0kUBjNkwwJ10TFy5EizucOs+fWvf91ciuB\/rknZyeVyBN+yDCOZiCFLNK5paYsOQ2fjmh7\/cM7Yl0qlhMsXZFgtUDLr0CYDLteExJMOi36Wxcj85S9\/oSgI+AYfoc8GVm\/qf21P+exkM8gEKcd+zo9+EyRn83QVxXngV5vnh3P5g++1PbWRkrbxjc7W9AfoCmH6YmCiYhSBs2cUNoI0eeEDd911l9mooXOx68lIxM4lnRU+ozclQaQTAMUsezlpRiWSFb0K0BgR9dhd2gMFHZXZxy3jdUwQWDnAo0MB4H7ATMUoSgezZUgeNlTo1PjilltuyV2jM2MhS+JSnwGR4zCAn\/G5LctsQicnGdHFjKp82rjpppvkoIMOMiTa\/tKXviSseN555x1h9cTS98MPPzR8\/WEmxcd6TMk5AcwY3PJhNsEeeMDFF19sNpzA4wL+5xrc1ksfYrlK\/\/TSSx9hMlAe+wUMPHocVKJT+zybTIUGA9XF7M4GnR5T0gd0lUffdPuPPgwNe5H3g1yiYhxTMBfU7koYwDQNHzkAHBqNXHnllWbLmtHkRz\/6kdCpGUUYYXCoXsNqPeqCu43CkXQS6qNbwT55XQZhI7aqDCWOUJ04x02DDw0gkegAKk\/JMXQAHJqCXRdcfULplqFtaJS0pcAgR5JiO3x8wJIY\/vr1683yl80RdmrhAfiK86QO9yeRffPNN4VZDBuxFSAh4CksX75cGAiIB34lNiQoS1\/sYHnM5g+JRdtPPPGEsDtOeyy70YNeSoA6bAxx7hwrQKc+stgDgCufAYRjgD4B3faZniN0L1BZt17spC5+BNTX2McxQF3VqT6ErkB99HjxtC585IL0I6s6wbVNSuopjxL7oCt4tY0cQLu0j0wuUWHEAXfDGAANXRhNQzTIcRDQmVgSuGcrRjMMpUMB4NCCdCW8rAeIA\/GwARrcKLFB3g+YtXUJB+4nV7\/02rC86EQtxWmQeLoUtpc36GaTgqUzMwgJz3UXNHgJVNcDxI2BkwEUAIdWXavaZ+tFJyqjqI6obORwHObi2HYnyzoezeLRNpsOzlKQ3VpkOAagUdrADiqzcTXguVVrzdK\/Em1znvZ5B+HEotjYBOlnwAwziGKzn2+aM0t0Lx50+eMfK+ZXLxvcNGxSmo0rDXuD\/FUMr6hE5ZqDxwvZRNCZ8JJLLjH2cIvGICF+mC0BP1G9LoVv4xwDdIQbbrjBPIPJIFFJ+MGYq+Tbd70i\/\/XHpoq0z3lyvpx3EJQqNkFtMGAWGkSxdfo113j65sYLL5RHhw+XhrPPlpXf\/KaRmT5ihECHJpn9DspC8aQOMtQDwAHoALhNf\/Tb3zZtwIPO8YZzzxVKGTrUlNCph13wAHD4lM0ZeWxDjhI+9mY2D6Qc\/2InKvdTeRCCLefPf\/7zOduY+aDBQybHKCNCZ+C5WjatWH6VCrgVw1b97NmzzWOJXnrHTbpLPuvaw8BvZs7ylXPXDaPbXWf8+PHmXijnG+RO\/I7\/iUO5Y2MPnDau9jWsXStTH3lE3l63TpY1NcmsiROFR+mAKf36yfiWFmlobTUl\/LmbNsmcDOTqZ3jLMrexZv\/qVzL7nHNEcTbKRg8ZInM6dxbqLDvwQFMPHdAA6AA4OuEBU7dsMbLw9Pi\/d+0S6AMz938poWMz9sFTgA+NEruRo4RvbF6\/XmT9eoOW8id2opbSiEK6GLlVxsaVpiW3JNjuHjhwoLldFAc\/+uSv5upy\/23UqFHyta99LUeD39qjrzle+mFPWbYx+7geNvT6t2xdZMYu2SuAnw1euv1klc59UNqpJ1ix71FCbKZDD7znHhn4859Lv5dekoGLF0POAXwOtAQHGpYskUE\/\/KEMuv9+UfzizO2lCZn6AzM74EYmMyBoPWgAdAAcngI0cMp6gdiJynY5t18YGbnnpifMaM6WPDxklB639BqlvWhx9dv1fvPXdfLVW5+X5WtbcuSNO1rl3W3Zp2woWeYCyP7mr+vl2X\/sl332H9tl7ovvGR3IAsNnvpLTBaK05Wu3c1gWwO\/4v9yxwXh74LRxeAqPWi9ed1m5UoCjMpcqyo9Tdmpuli7vvRenal3WiZ2onO3YsWOF5RUPZPMUB7dXGP3pJPCQKRbYDeZJHXYTAXBoxer1qq8Jmk3CdXLB71+TxiVb5cJZb5gEnPviplzSkqRuwJrpxgAAEABJREFUHdDGzX2jDZlERh8JSkmSQ5v2dHMbuVIf4P9yx8ZrwPSiTT\/88FKfXofTV1Si4i3uy9n36cDpJPBKAdyS4aKepSIADq2QbhKjkIwfv2n7HiHpVr6zS17esMckJwkIza9OEB1bSHLqgyOLbmbrOS9s4tAAicwMTGkIRf6UOzYMmAycDKAAODS32c0e77a6ZZLjYA8UnajB6qNxWbLxBAsdzK5J4jMAAOA2zwsnGUgMlrFefC8aycFM58UrlsZymCR16xn+QLNcv2C9HHHtM5mBYV0GsktpZBkYOA\/AXa+qx1bjDJgMnAygADg0SyQ86jjhZTugZE0laqn8T8LR2enkJEkYvWHlwuiKI4O9dj3OQQeb5ZlrZs7F5tcKzsDJAAqA14pd7c2OSInKRhHPm+pN9KASOeSr4TB7o+bdbf8f2YRaSAps0OQlYbm2vXLhFt9zwdf4PCgmykMOeV9l1WA4TjVaLU+bjlNyvZESVZemjJ4AD8vzoANPZnAMgEPjwXrkS25xCIV0chWjszMj6XE9lsz2nNP6PYeY+7Ve54CvuWwgBkCtxsbLdkNzHFMkP94eiJSotgpGZF4gdyckHQYat2iQsetUCmczyG6L2YiObtNsPIhny9ULjt9rNTb14sOq2BnQaOxEDdBZdVbUxGNpGbVOtU5y9+nZT4VUq\/2KtOs4FWmmnhqJnajMnNwvdc+cjObQ4CFTaWewTIzaZr0kKefV2qOP7\/IXPoDf8T9xIB7QAHBo8JCBVjPgOPtNueUWkcbG\/ccJJrETFd+xy8cyl4ccdKMCHBo8ZCoNfptH3H6ptC3lam\/y33YWVI3\/iQPxqJXYFDRaBRxHhGR1HKV0+LKoRMV73PNk88IGaPBqCbjdUUv2FGNL2HMhDnZcwKFFaZsHGfg2kSY7b+XY9e1X6cBtXmjccUKLdlTBSInK0omb2pRhHYYsdcLKe8nRAbSjgHvJFEMrZulbTLulrKt+pgyrF9mg2MDnz1tMmzZNSHJ29HkrR2NAEvOGDy+NA+DQwrbfRu7449scmoNLLzVF8iPRlr5c1\/ByN9+KJXF4UdzPiQQTGb5cx8fQ\/OQK0Qk8HYCOAIBDK1TPzQ9KRvcusbtuPRyXIzbo5JaPzsIcDxgwIPel+7Avjsf23+jRsau2t4qRZlROnmARPEZY\/nwEyegFyCIT9ptJyHtB2TuDV6N1Sqt0bHhbptCL42FcyZ\/c2PPFLxrR1oYGAefridANMfmJNqO6\/cUX1khGL2Azwy0f5zhKZ1i3ZZd5y8WvHYLvBX7y9UwvR2xYyfD5TPuzq\/bbMjYexXdbpkyRTX36yKY5c8TgnTvLpk2bDETRUxOyjlMWMyLPqGWxooBSuwPYuLva+HlrzZsubroea\/DdZTJyq4f8S71e5VJGl8L+0vmcoDdo+OsKvXr1ksMvuMAAOAA9X1PHpNRFooYNDfcYg2QJvhfwullQvY7CY0dXL2PYZOITrpw7Scq+BNenzNTQFFjxeOFKC1PyJf8uXbpIHvTtG6Z6h5Cpi0QtRWcgmnkdYV\/ngJeAmD9NqJcxbNrx\/StNUh6ScCep1+rGi5b4tngP1HyiegXei8YHxop3R6LB9gAzKn+5gJnUa8+Bl8R5WZxrVwAcmq0jhztODk2Q6B6o+UQl8HQAOgIADi36qYq5fuURw3p\/mybOucepw5+r4O8Juf84ky6LeUkcnJfGAXBoXm0184eh02kvVkIL4YFSJ2qIJqOJEHg6AB0BAIcWTUtWmid6+HJCobdpstK1\/Rt0X7hUluNnbq\/pclhLXRbTDjOt0sGh+QKPBfoyE0aQB4pOVH2wgU0IHoDgmGRi2RTUcBQeHaBQZ\/is65EFVdrPAWtH17Jg5ToUIBbEBShXbOrQLXVpclGJyi5hKb6UX03PMcNWs\/1ytd0eYlMu39Sj3tiJym4gz33yScpyf429XI7lepXlcLn0V0tv3cXGcarlqrppN3ai1toZRt315WPZdTab1prLK2OP41SmnRpvJXai8lwp99Yq8TX2cviwPV+b1ntsyhHviul0nLI0FTtRsYZNHpa+5fxSPu2EgTCbSbYelr32cXvDayk2Rfk22Sk27isqUdHAc5+6I6slnQRerUF7nkW9fF3q2LBz7P7UqL2zDO5lR0Ir3gNFJ2rxJlROQ0dL1FJ6lg0qvrdk6+QBFO6p8p4wAA7NlqkTvObNjJSoBIsRlftyhQA55KN4gHuv3INl5LbrMVJre+A2T\/Gom0lar15L96CDr\/G5+imoRA75KOfO00mHHnpomyrJu8Jt3FHWg0iJyiaFvjSuy1y\/Ejnkw1pPkvLX4Pjch12HEZqRmhEbAIdmyyS4CL7G537xsOnIIR\/Wb\/j7lVdekTFjxrSpwssSYV8c5z1gv9cJ4fmBX502hnSAg0iJWi5\/0BH0+V2+sm+3k4zatjeqgz\/wwAPCa268TeO2wH5Bwsbdci0tLbJli\/ef5IDufkdYj7dn6rl1dcTj2InK0oklVNASCx5PyBRyLB1gwYIFwveY3LJhR+2OtvR1+8k+LmVs9DKEjSm7jah4jx495PDTTsuvdumlctSAAeL1njC0w7t3z6\/TASmxE5WlE\/dRmQFZrurSChwaf\/tk1apVsnHjRimUrL179xbAz\/\/2SL0f95P2p7eHj5j5n91+TtzYECcGV4C9gs2bN8u8efNkdMBHxhhItWUbV5qW5uVwXgTPJKbSTDlkSP4L4\/veE+b9YeoZuQ7+EztRGbXnzp0rfOSZjqF+BIcGb\/fu3cJ9Vh41VH41S\/cGTDVtKWfbcWPDi+E64LIXgB4GXt5aInnZQ2hqahI+x8Lliteg6UUr57nWkm4+N9M8aVJZTIqdqHGtcY\/abCIV0mWP1DZu14v6wINdN8G9PeB+ze3ee+8VVkt84Awe+wq8H0zSAuDQvLV5UB1HxHE8GBaJGTidtgglRNNpkXQ6nELHEXGcrKzjZEvrlyS9qFcvobTIJUNjJyozJ0tf7q0x8qpF4NDgIUNiHXPMMcr2\/NxHjumBeI3QXjR31ZEDvih\/v+lMOe6ILm5Wuz\/G7\/ifOBAPPWFwaPCQccdG5cKWJCtLZGZcABxa2PqSTouk04XF0+n9Mum0iOPsPwZzHJF0Giwa8NTTM8+IAAwIjtO2fjotkk6LwANUjnLdOpF0WqSxUaSxUZqHDStbkmJU7ESlMk8gscz1+\/sm3PO8++67pZgPcDNCM1IzYgPg0GhfgY0kgGMSdNvvhsrMkaf4JinJixzywFkndjfy1AOHD8CrVShkX3Gx8T5rNpSWLl1qbgWpBO3ochlc6b5l5po0xyNRcgchkXQ6X5Ak8tLlOFlZxxFxnCzu9ZtOi\/zhDyIkXwZan3pK+L5w6333Zenw0O842WPHEXGcbIJDV\/DSXSJaUYmKDQRPA6UlNHgEji8ERBplqWgBdRmpGbEBcGiWiEEP2L3VJObIAb3Msf5o4lEqjdItNzIzA0MnwRdeeZrM+MEpcnS3TjL8lEMg50GhRMmrUEJC2LaJg8ZES2iYUorYoCcyOE62iuOIOE4WL\/RLItgyjrP\/KJ3O\/kGpdFrEcfbTwdLpbDLpDJhJQkmn4fiD40jroEHStGyZSdY8nf41y8opOlFLaR3LMUZs7Uyqm06lHQ1c6VqSpN3+d4LcMywlg07qrmRTkngT\/rO3PD7uNCFZSUgS0TD3\/dh1SAIA2vzLT5XGYT3kz5f1NYMA9XQ5TSKje5+KXIF+paMHhpbgpQDOo9Q6S2FXKB3p9P7kCVVhnxDJlkkiIWkzeOsvf5lNJI73ieSKdDo78zETptMi1INJ6SUPr8ahqERlKWr\/pS92BhW4x8o1USXPf+XKlcIupRt6f7re0H\/57x\/JD3t\/KBvf+rt02vqmOF12CUl+wmfvGL673vtvr5bZs2fLB68vM4MAdajLgACO3t+fmzI60T3ksM0Gh\/7khQcLNErkL+73uTauaOjUIuMPWyZDP\/e6qB1tBKwDbLQOQ6E1HZvM7ZcV773n6XN3DHLH1MncZcgdn3ee\/HrMGHk4cwtJaeoYNnRWZG4FKd0um5ubVUxW+PSXl156ycSdJ+HsukH4hg0bcnrLgcROVHZrJ0+ebLbqdbazS2ZGZshyGO3W2dDQIGeccYZMnz5dWBqHhZaHxgsz8YRxl3nWGzVqlPBUDtfYfjqp+\/jt18rMm6+UVx\/4nzZ64Gm9Rb8eJV3efEy6\/t8sMzhsXb1U0P3KvN\/JtoWTjB3YQlICyHKe4IcsnyoHvftsZnBZA0kGnXS4Kf1+2kNs1G9+pVdsRn70kdnQuWjNmjZxsHUMnjjRuI1kvnHmTE85L922Di\/8hhtuMH2wIdMXTQO+P\/EYB8SrJsI9UkaR8zIjW1wdpaqHc6ZOnSrc+6tlmD\/xB\/LIbeOEJTS42vrQ\/Xca2ynhAfCfuPRYIwt9wfXDMvhXzaYXy+sg33XU2IyfP1+a\/\/Y3mfLnPxt\/qn\/dJTLs9BaSc9crdEwfpC8GxSYuL3aidu3aVezbLnENKFU9HMTucz3Af\/Q\/SfzshAfApwTAFQolKf5MYjPQ17\/4sSGzWQSAlxLog\/i\/HBA7UXk+l6eOuC9X6WvRcjiiPelMYtOeopk9l9iJSnKSpDxSxqikm0haVmMzKXtKyW8Sm\/bXB2InKhtFbBjZG0g2Dg+ZcrvMfiRxyZIl5WkuolYe9NABi9JtV5DN9m4tmxZsDEVs3jyQgP\/teNg4vCQ2J0g1YhM1liofO1FVgV+5evVqYWT345eCTgLwwD\/b5jyHygxf7jYL2Y1NvJCATSQHdl133XVCAlIXvp\/NJCU76VdccYXw5pFk\/j344IOZ39L+T2KzQmo1Nn6RLmmi0tGYBRipxo0b59dmyeiLFy8W\/tIYswPLbza3tIOXrJGIinhYw56x+vfvL927dxdeGUNVkM38USbu8\/GIpF5n8pcI8Ct1iwF0JLEZJrUYmzBxLUmi6lKPTslMMmLEiDYOCWNIVBk6Hu+6uh\/Q50HzqLoqJV\/IZpI5lUpJz549cyZxC4zbLTlCRCSJTTiHVSM24SzLSsVOVJaYbBgxe06ZMsVoI0FZUvBeoyFU4EcTlRmI7\/dUoMlITfBRMCowiFECQTazKuD2CnIkbLdu3UAjQV3FJtKZlVa4GrGJewaRE1VHaJaaLS0twmNWJCdJGteI9lqP61EGMd4wYnle7vNMYhPew5WOTXjLvCUjJSojNRslbJCQnMW+GeNtUjSqLnV16RKtdvmk6Qh8EQFfcd1qtxRks73UZSm8Y8cOu6ovnsTG1zV5jErHJs+AGIRIicqsMGPGDGEXkyUvwEnHaLfoKn5LXV1WFt1AEQrwCT5itWEnaSGbvZa69lI4yKQkNkHe2c+rRmz2tx4fi5SoNMO7oMykzKgsd5k1SFhd7yNTKeA5Y2Z4ZhM2sZiN7GvBStlht8NtGJJ02rRpgq9sHniQzXzgjY9c40tWCPwBrsGDBwsJTt1CQCgimkwAAAPlSURBVHtJbPy9VM3Y+FsVjhM5UVGrwKYRCcvMoR2MpOWGvsqUs2S24vYM18sMGJW6Fgw6J75DvHPnTsEefKHA9SP1gmwmIXlTh69i6IBzySWXUC0yJLHJd1mtxCbfssKUohJV1dsjOZ8JZUZgR5iZTmXKVWqHZMAgCcrVTli9vNiOLW6ArjqCbLZ9ydsaJK\/Wi1Pa+pLYjDUPOtRKbKLEsySJajdIh8QR9o1lm5\/g1fNAEpvq+b7YlkueqMUalNRPPJB4IN8DSaLm+6SqlKTxxANeHkgS1csrCS3xQI15oF0mKtvwfh9d011YvfWBbCVjwn08Ho7n9ktQu9g1fPjwsr+BFGRDOXicVxKb6J5tl4lq73SyscX9XgBcga9T8GYKstHdFq8Gu+B8gI1bMIV2c7Hr\/PPPFx5BjNdabdbivPReL7EgLgC4QhKb\/Ni1y0TNP83aoHDbqk+fPp4PQnhZSAdes2ZN7l1WL5mEFt4DQZK1HpsOm6gswXjqh5KZjvu+PE2kyzJKeDyooMtl95KVZazyKJH16wy0wVNUPJmkMix\/0UldQNtUPo8FMqvyWVGldYQSvyexaRvpDpuobd2QPVq4cKHwl8pYgvGnBfkTGnA41kcU9YsLJCVflICufBIROnXcoC+06xNH8BsbG4VX86gP8GUHvvBAAsMHeHaZL0KQ6Bx3VOjosUkS1er5+lfOIDHz8ScGWX5yzDuiPCAPTiJxfWs\/ssjsxzHJ6pVUvDFDffSoDl58B1fggQT300g8qL93797cFyJUtqOVHT02SaJaPZ7Zyzr0RfniAi8AuJ\/n5di3kovBZhKbJlwbeS17VZxETaVSHT5RO3psaj1Rtb\/WVMl7orw0z7umLFltiPLoJM8mU5dlcb9+\/YSltvs6taZOvA6Maa+xSRI1RudjluODZSxnY1TPq8LsypJXE5a3PFSIjsfSlzaVlpT+HsBP7TE2SaL6x9yXw\/Uo10y8jsYOpQryeh+7uFzDKk1LvizI628sm6Ehgyx1OAbsrxByDJCoqVTbD55BT8DbA+01Nkmiese7IJWNH3ZpWa5yjQmwOcRymBnSrUBfCmfWhIfMHXfcIezoUhdA18SJE9vcZ7U\/L0q9BAp7oD3GpkMkKu9\/AnaIeUKGnVtKRmGuLblmVBlwaPCgkVgsT+kEHAPgXGMqwEcOnhugc2+QxFMeumlD61PSrvLZPeaBh9GjRyuplGVN6CIugG0MMUliY3tEpEMkattTrt4Rt3pIPHu5HGQNO8JRnmQK0pXwgj1Q67FJEjU4fiXlMoOOHz9e3A81eDVCMi9atEj4KoMXP6GV1gO1Hpt\/AQAA\/\/9tZszxAAAABklEQVQDALIJVnCyLF0eAAAAAElFTkSuQmCC","height":83,"width":187}}
%---
%[output:2b132b64]
%   data: {"dataType":"text","outputData":{"text":"[Upper Body and Trunk]\nItem 1 (Shoulder Position): Not Available\nItem 2 (Elbow Flexion): Not Available\nItem 3 (Arm Swing): Not Available\nReason: GAITEX 9-IMU dataset does not include\nupper-arm and forearm sensors.\n\nItem 4 (Trunk Static)   : 0 分\nItem 5 (Trunk Stance Sag): 0 分\nItem 6 (Trunk Stance Cor): 1 分\nItem 7 (Weight Shift)   : 2 分\nItem 19 (Trunk Swing Sag): 0 分\nItem 20 (Trunk Swing Cor): 1 分\n\n[下肢左側 (基於 234 步特徵收斂)]\n- Stance Phase -\nItem 8  (Pelvic Drop)   : 0 分\nItem 9  (Hip Extension) : 1 分\nItem 10 (Hip Rot Stance): 1 分\nItem 11 (Knee IC)       : 0 分\nItem 12 (Knee Load Res) : 0 分\nItem 14 (Knee Pre-Swing): 3 分\nItem 16 (Ankle Inv Stance): 2 分\nItem 17 (Ankle PF Pre-Sw): 1 分\n- Swing Phase -\nItem 21 (Pelvic Hike)   : 0 分\nItem 22 (Pelvic Tilt)   : 0 分\nItem 23 (Pelvic Rot Swng): 0 分\nItem 24 (Hip Swing Peak): 3 分\nItem 25 (Hip Rot Swing) : 1 分\nItem 26 (Knee Init Swng): 2 分\nItem 27 (Knee Mid Swing): 3 分\nItem 28 (Knee Term Swng): 0 分\nItem 29 (Ankle Mid Swng): 0 分\nItem 30 (Ankle Inv Swng): 1 分\n\n*注意: Item 18\/31 無法透過 IMU 量測；Item 13\/15 動態軌跡過於複雜，目前採用極值簡化。\n==========================================\n","truncated":false}}
%---
