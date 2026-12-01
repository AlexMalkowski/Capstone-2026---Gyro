%% CFP Co-rotating Post-Process

clear; close all;

folderPath = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Direct Drive\theta";

% Get all files in a specific folder (use '*.txt' or '*.csv' to filter by type)
files = dir(fullfile(folderPath, '*.csv')); 

% Remove the '.' and '..' directory entries
files = files(~[files.isdir]); 

% Extract just the filenames into a string array
fileNames = string({files.name});
N = length(files);
v = zeros(1,N); a = v; settleTA = v; settleTB = v; PeakSettle = v; PeakSyncError = v; PeakError = v;

for i = 1:N
    [v(i), a(i), time, AngleA, AngleB, ErrorA, ErrorB, ...
        SyncError, settleTA(i), settleTB(i), TargetA, TargetB] = process(fullfile(folderPath, fileNames(i)));
    PeakSettle(i) = max(abs([settleTA(i), settleTB(i)]));
    PeakSyncError(i) = max(abs(SyncError));
    PeakError(i) = max(abs([ErrorA; ErrorB]));
end

figure(1);

ax1 = subplot(3, 1, 1);
scatter(a, PeakError, 'filled');
title('Acceleration vs Peak Tracking Error');
xlabel('Acceleration deg/s^2');
ylabel('Peak Error (deg)');
grid on;

ax2 = subplot(3, 1, 2);
scatter(a, PeakSyncError, 'filled');
title('Acceleration vs Peak Sync Error');
xlabel('Acceleration deg/s^2');
ylabel('Peak Sync Error (deg)');
grid on;

subplot(3, 1, 3);
scatter(a, PeakSettle, 'filled');
title('Acceleration vs Peak Settling Time');
xlabel('Acceleration deg/s^2');
ylabel('Peak Settling Time (ms)');
grid on;

linkaxes([ax1, ax2], 'y');

%% Scissoring 

folderPath = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - Critical Function Prototype\CFP CSVs\Direct Drive\gamma";

% Get all files in a specific folder (use '*.txt' or '*.csv' to filter by type)
files = dir(fullfile(folderPath, '*.csv')); 

% Remove the '.' and '..' directory entries
files = files(~[files.isdir]); 

% Extract just the filenames into a string array
fileNames = string({files.name});
N = length(files);
v = zeros(1,N); a = v; settleTA = v; settleTB = v; PeakSettle = v; PeakSyncError = v; PeakError = v; PeakGammaVelocityError = v;

for i = 1:N
    [v(i), a(i), time, AngleA, AngleB, ErrorA, ErrorB, ...
        SyncError, settleTA(i), settleTB(i), TargetA, TargetB] = process(fullfile(folderPath, fileNames(i)));
    PeakSettle(i) = max(abs([settleTA(i), settleTB(i)]));
    PeakError(i) = max(abs([ErrorA; ErrorB]));
    GammaTarget = TargetB-TargetA;
    VGammaT = gradient(GammaTarget, time/1000);
    Gamma = AngleB-AngleA;
    VGamma = gradient(Gamma, time/1000);
    PeakGammaVelocityError(i) = max(abs(VGamma - VGammaT));
end

figure(2);

ax3 = subplot(3, 1, 1);
scatter(v, PeakError, 'filled');
title('Velocity vs Peak Tracking Error');
xlabel('Velocity deg/s');
ylabel('Peak Error (deg)');
grid on;

ax4 = subplot(3, 1, 2);
scatter(v, PeakGammaVelocityError, 'filled');
title('Velocity vs Peak Velocity Error');
xlabel('Velocity deg/s');
ylabel('Peak Velocity Error (deg/s)');
grid on;

subplot(3, 1, 3);
scatter(v, PeakSettle, 'filled');
title('Velocity vs Peak Settling Time');
xlabel('Velocity deg/s');
ylabel('Peak Settling Time (ms)');
grid on;

%linkaxes([ax3, ax4], 'y');

%% Helper Functions

function [v, a, time, AngleA, AngleB, ErrorA, ErrorB, SyncError, settleTA, settleTB, TargetA, TargetB] = process(filename)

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

ErrorA = TargetA - AngleA;
ErrorB = TargetB - AngleB;
SyncError = AngleA - AngleB;

settleTA = findsettle(time, AngleA, TargetA);
settleTB = findsettle(time, AngleB, TargetB);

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