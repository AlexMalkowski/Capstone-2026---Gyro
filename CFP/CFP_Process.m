%% CFP Co-rotating Post-Process

clear; close all;

folderPath1 = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Direct Drive\theta";
folderPath2 = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Direct Drive\theta_2";

[corotate1] = corotatedat(folderPath1, '*.csv');
[corotate2] = corotatedat(folderPath2, '*.txt');

corotate = [corotate1; corotate2];
corotate(corotate(:, 1) == 100000, :) = [];
a =                 corotate(:,1);
PeakSettle =        corotate(:,2);
PeakSyncError =     corotate(:,3);
PeakError =         corotate(:,4);
PeakSteadyError=    corotate(:,5);
a_accel =           corotate2(:,1);
PeakAccel =         corotate2(:,6);

figure(1);

ax1 = subplot(3, 2, 1);
scatter(a, PeakError, 'filled');
title('Acceleration vs Peak Tracking Error');
xlabel('Acceleration deg/s^2');
ylabel('Peak Error (deg)');
grid on;

ax2 = subplot(3, 2, 2);
scatter(a, PeakSyncError, 'filled');
title('Acceleration vs Peak Sync Error');
xlabel('Acceleration deg/s^2');
ylabel('Peak Sync Error (deg)');
grid on;

subplot(3, 2, 3);
scatter(a, PeakSettle, 'filled');
title('Acceleration vs Peak Settling Time');
xlabel('Acceleration deg/s^2');
ylabel('Peak Settling Time (ms)');
grid on;

subplot(3, 2, 4);
scatter(a, PeakSteadyError, 'filled');
title('Acceleration vs Peak Steady Error');
xlabel('Acceleration deg/s^2');
ylabel('Peak Steady Error (deg)');
grid on;

subplot(3, 2, 5);
scatter(a_accel, PeakAccel, 'filled');
title('Motor Acceleration vs Vibration Acceleration');
xlabel('Acceleration deg/s^2');
ylabel('Vibration (g)');
grid on;

%% Scissoring 

folderPath1 = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Direct Drive\gamma";
folderPath2 = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Direct Drive\gamma_2";
folderPath3 = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Spur Gear Drive";

[scissor1] = scissordat(folderPath1, '*.csv');
[scissor2] = scissordat(folderPath1, '*.txt');
[scissor3] = scissordat(folderPath2, '*.txt');
[scissor4] = scissordat(folderPath3, '*.txt');

scissor = [scissor1; scissor2; scissor3];
scissor(scissor(:, 1) == 100000, :) = [];
v =                 scissor(:,1);
a =                 scissor(:,2);
PeakSettle =        scissor(:,3);
PeakError =         scissor(:,4);
PeakGammaVelEr =    scissor(:,5);
PeakOffAxisEr =     scissor(:,6);
PeakSteadyError=    scissor(:,7);
v_accel =           scissor3(:,1);
PeakAccel =         scissor3(:,8);

v_SP =                 scissor4(:,1);
a_SP =                 scissor4(:,2);
PeakSettle_SP =        scissor4(:,3);
PeakError_SP =         scissor4(:,4);
PeakGammaVelEr_SP =    scissor4(:,5);
PeakOffAxisEr_SP =     scissor4(:,6);
PeakSteadyError_SP=    scissor4(:,7);
PeakAccel_SP =         scissor4(:,8);

figure(2);

ax3 = subplot(3, 2, 1);
scatter(v, PeakError, 'filled');
hold on;
scatter(v_SP, PeakError_SP, 'filled');
hold off;
title('Velocity vs Peak Tracking Error');
xlabel('Velocity deg/s');
ylabel('Peak Error (deg)');
legend('Direct Drive', 'Spur Gear');
grid on;

ax4 = subplot(3, 2, 2);
scatter(v, PeakGammaVelEr, 'filled');
hold on; 
scatter(v_SP, PeakGammaVelEr_SP, 'filled');
hold off;
title('Velocity vs Peak Velocity Error');
xlabel('Velocity deg/s');
ylabel('Peak Velocity Error (deg/s)');
legend('Direct Drive', 'Spur Gear');
grid on;

subplot(3, 2, 3);
scatter(v, PeakSettle, 'filled');
hold on;
scatter(v_SP, PeakSettle_SP, 'filled');
hold off;
title('Velocity vs Peak Settling Time');
xlabel('Velocity deg/s');
ylabel('Peak Settling Time (ms)');
legend('Direct Drive', 'Spur Gear');
grid on;

subplot(3, 2, 4);
scatter(v, PeakOffAxisEr, 'filled');
hold on;
scatter(v_SP, PeakOffAxisEr_SP, 'filled');
hold off;
title('Velocity vs Off Axis Error');
xlabel('Velocity deg/s');
ylabel('Off Axis Error (deg)');
legend('Direct Drive', 'Spur Gear');
grid on;

subplot(3, 2, 5);
scatter(v, PeakSteadyError, 'filled');
hold on;
scatter(v_SP, PeakSteadyError_SP, 'filled');
title('Velocity vs Peak Steady State Error');
xlabel('Velocity deg/s');
ylabel('Steady State Error (deg)');
legend('Direct Drive', 'Spur Gear');
grid on;

subplot(3, 2, 6);
scatter(v_accel, PeakAccel, 'filled');
hold on;
scatter(v_SP, PeakAccel_SP, 'filled');
title('Velocity vs Peak Vibration Acceleration');
xlabel('Velocity deg/s');
ylabel('Peak Vibration Acceleration (g)');
legend('Direct Drive', 'Spur Gear');
grid on;

%% Helper Functions

function [v, a, time, AngleA, AngleB, ErrorA, ErrorB, TargetA, TargetB, Ax, Ay, Az] = process(filename)

[~, nameOnly, ~] = fileparts(filename);
parts = split(nameOnly, "-");
cleanParts = replace(parts, "neg", "-");
numbers = str2double(cleanParts);

v = numbers(2);
a = numbers(3);

data = readmatrix(filename);
time = data(:, 1);
time = time - time(1);
TargetA = data(:, 2);
AngleA = data(:, 3);
TargetB = data(:, 5);
AngleB = data(:, 6);

if width(data) >= 10
    Ax = data(:, 8);
    Ay = data(:, 9);
    Az = data(:, 10);
else
    Ax = zeros(height(data), 1);
    Ay = zeros(height(data), 1);
    Az = zeros(height(data), 1);
end

ErrorA = TargetA - AngleA;
ErrorB = TargetB - AngleB;

end

function [t, settle_index, start_index] = findsettle(time, position, target)

velA = diff(position) ./ diff(time/1000);
[~,idx] = max(abs(velA));
steady = mean(position(end-20:end));
start = mean(target(1:20));

for i = length(time):-1:idx
    if abs(position(i)-steady) > 0.5
        settle_index = i;
        break;
    end
end

for i = 1:idx
    if abs(target(i)-start) > 0.5
        start_index = i;
        break;
    end
end

t = time(settle_index)-time(start_index);

end


function [data] = scissordat(folderPath, filetype)

% Get all files in a specific folder (use '*.txt' or '*.csv' to filter by type)
files = dir(fullfile(folderPath, filetype)); 

% Remove the '.' and '..' directory entries
files = files(~[files.isdir]); 

% Extract just the filenames into a string array
fileNames = string({files.name});

N = length(files);
data = zeros(N, 8);
v = zeros(1,N); 
a = v; 
settleTA = v; 
settleTB = v; 
PeakSettle = v; 
PeakError = v; 
PeakGammaVelocityError = v;
PeakOffAxisEr = v; 
PeakSteadyError = v;
PeakAccel = v;

for i = 1:N
    [v(i), a(i), time, AngleA, AngleB, ErrorA, ErrorB, TargetA, TargetB, Ax, Ay, Az] = process(fullfile(folderPath, fileNames(i)));
    
    [settleTA(i), settleiA, strtiA] = findsettle(time, AngleA, TargetA);
    [settleTB(i), settleiB, strtiB] = findsettle(time, AngleB, TargetB);

    steadyErA = mean(abs(AngleA(settleiA:end-20)-TargetA(settleiA:end-20)));
    steadyErB = mean(abs(AngleB(settleiB:end-20) - TargetB(settleiB:end-20)));
    PeakSteadyError(i) = max(abs([steadyErA, steadyErB]));

    thetag = (AngleB-AngleA)/2 + AngleA;
    thetag_target = (TargetB-TargetA)/2 + TargetA;
    PeakOffAxisEr(i) = max(abs(thetag - thetag_target));

    PeakSettle(i) = max(abs([settleTA(i), settleTB(i)]));
    PeakError(i) = max(abs([ErrorA; ErrorB]));

    GammaTarget = TargetB-TargetA;
    VGammaT = gradient(GammaTarget, time/1000);
    Gamma = AngleB-AngleA;
    VGamma = gradient(Gamma, time/1000);
    PeakGammaVelocityError(i) = max(abs(VGamma - VGammaT));

    PeakAccel(i) = max([max(abs(Ax)), max(abs(Ay)), max(abs(Az-1))]);
end

data(:,1) = v;
data(:,2) = a;
data(:,3) = PeakSettle;
data(:,4) = PeakError;
data(:,5) = PeakGammaVelocityError;
data(:,6) = PeakOffAxisEr;
data(:,7) = PeakSteadyError;
data(:,8) = PeakAccel;

end 

function [data] = corotatedat(folderPath, filetype)

% Get all files in a specific folder (use '*.txt' or '*.csv' to filter by type)
files = dir(fullfile(folderPath, filetype)); 

% Remove the '.' and '..' directory entries
files = files(~[files.isdir]); 

% Extract just the filenames into a string array
fileNames = string({files.name});

N = length(files);
data = zeros(N, 6);
v = zeros(1,N); 
a = v; 
settleTA = v; 
settleTB = v; 
PeakSettle = v; 
PeakError = v; 
PeakSyncError = v;
PeakSteadyError = v;
PeakAccel = v;

for i = 1:N
    [v(i), a(i), time, AngleA, AngleB, ErrorA, ErrorB, TargetA, TargetB, Ax, Ay, Az] = process(fullfile(folderPath, fileNames(i)));
    
    SyncError = AngleB-AngleA;
    
    [settleTA(i), settleiA, strtiA] = findsettle(time, AngleA, TargetA);
    [settleTB(i), settleiB, strtiB] = findsettle(time, AngleB, TargetB);
    
    steadyErA = mean(abs(AngleA(settleiA:end-20)-TargetA(settleiA:end-20)));
    steadyErB = mean(abs(AngleB(settleiB:end-20) - TargetB(settleiB:end-20)));
    PeakSteadyError(i) = max(abs([steadyErA, steadyErB]));

    PeakSettle(i) = max(abs([settleTA(i), settleTB(i)]));
    PeakSyncError(i) = max(abs(SyncError));
    PeakError(i) = max(abs([ErrorA; ErrorB]));
    if sum(abs(Ax)) > 0 && sum(abs(Ay)) > 0
        PeakAccel(i) = max([max(abs(Ax)), max(abs(Ay)), max(abs(Az-1))]);
    else
        PeakAccel(i) = 0;
    end
end

data(:,1) = a;
data(:,2) = PeakSettle;
data(:,3) = PeakSyncError;
data(:,4) = PeakError;
data(:,5) = PeakSteadyError;
data(:,6) = PeakAccel;

end