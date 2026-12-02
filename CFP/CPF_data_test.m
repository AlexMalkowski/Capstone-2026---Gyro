%% Co-rotating

clear; close all; 

folderPath = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - " + ...
    "Critical Function Prototype\CFP CSVs\Direct Drive\theta";

file = fullfile(folderPath, 'neg1.57-2000-20000.csv');
data = readmatrix(file);

time =      data(:, 1);
time = time - time(1);
TargetA =   data(:, 2);
MotorA =    data(:, 3);
TargetB =   data(:, 5);
MotorB =    data(:, 6);

ErrorA = (TargetA - MotorA);
ErrorB = (TargetB - MotorB);
SyncError = (MotorB - MotorA);
SyncError = lowpass(SyncError, 10, 1000);

[t_settleA, settle_idxA, start_A] = findsettle(time, MotorA, TargetA);
[t_settleB, settle_idxB, start_B] = findsettle(time, MotorB, TargetB);

fprintf('MotorA Settling Time %.2f ms\n', t_settleA);
fprintf('MotorB Settling Time %.2f ms\n', t_settleB);

figure(1);
yyaxis left;
plot(time, MotorA, LineWidth=2, Color="b");
xline(time(settle_idxA), '--');
xline(time(start_A), '--');
ylabel('MotorA Angle (deg)');
yyaxis right;
plot(time, ErrorA, LineWidth=1, LineStyle="-", Color="r")
ylabel('MotorA Error (deg)');
xlabel('time (ms)');
legend('Angle', 'Error');
title('MotorA Angle & Error');
grid on;

figure(2);
yyaxis left;
plot(time, MotorB, LineWidth=2, LineStyle='-', Color="b");
hold on;
plot(time, MotorA, LineWidth=2, LineStyle='--', Color="c");
ylabel('Angle (deg)');
yyaxis right;
plot(time, SyncError, LineWidth=1, LineStyle="-", Color="r");
ylabel('Sync Error (deg)');
xlabel('time (ms)');
legend('Angle A', 'Angle B', 'B-A Error');
title('Motors Angles A, B & B-A Error');
grid on;

%% Scissoring

clear; close all;

folderPath = "C:\Users\alexa\OneDrive - UBC\julieib@student.ubc.ca's files - Capstone 2026 - Group 2\Dossier 7 - " + ...
    "Critical Function Prototype\CFP CSVs\Direct Drive\gamma";

file = fullfile(folderPath, 'neg90-180-3000.txt');
data = readmatrix(file);

time =      data(:, 1);
time = (time - time(1));
TargetA =   data(:, 2);
MotorA =    data(:, 3);
TargetB =   data(:, 5);
MotorB =    data(:, 6);
ErrorA = TargetA - MotorA;
ErrorB = TargetB - MotorB;

t_s = time / 1000;                       % ms -> s
fs  = 1 / median(diff(t_s));             % actual sample rate
fc  = 10;                                % Hz

Gamma       = MotorB - MotorA;
GammaTarget = TargetB - TargetA;

Gamma       = lowpass(Gamma,       fc, fs);
GammaTarget = lowpass(GammaTarget, fc, fs);

VGamma  = gradient(Gamma,       t_s);   % deg/s
VGammaT = gradient(GammaTarget, t_s);   % deg/s
GammaVelocityError = VGamma - VGammaT;   % consistent with what's plotted

thetag = (MotorB-MotorA)/2 + MotorA;
thetag_target = (TargetB-TargetA)/2 + TargetA;

thetag       = lowpass(thetag,       fc, fs);
thetag_target = lowpass(thetag_target, fc, fs);

%Vthetag = gradient(thetag, time/1000);
%Vthetag_target = gradient(thetag_target, time/1000);

figure(3);
yyaxis left;
plot(time, MotorA, LineWidth=2, LineStyle ='-', Color="b");
hold on;
plot(time, MotorB, LineWidth=2, LineStyle ='-', Color="c")
ylabel('Motor Angle (deg)');
yyaxis right;
plot(time, ErrorA, LineWidth=1, LineStyle="-", Color="r")
ylabel('MotorA Error (deg)');
xlabel('time (ms)');
legend('AngleA', 'AngleB', 'Error');
title('MotorA Angle & Error');
grid on;

n=50;

figure(4);
plot(time(1:end-n), VGamma(1:end-n)*pi/180, LineWidth=2, LineStyle='-', Color="b");
hold on;
plot(time(1:end-n), VGammaT(1:end-n)*pi/180, LineWidth=2, LineStyle='--', Color="c");
ylabel('Gamma Velocity (rad/s)');
legend('Gamma dot', 'Gamma dot Target');
title('Scissor velocity Gamma dot & Gamma dot Error');
grid on;

figure(5)
plot(time(1:end-n), GammaVelocityError(1:end-n)*pi/180, LineWidth=1, LineStyle="-", Color="r");
ylabel('Gamma dot Error (rad/s)');
xlabel('time (ms)');
legend('Gamma dot Error');
title('Scissor velocity Gamma dot & Gamma dot Error');
grid on;

figure(6)
plot(time, thetag, LineWidth=2, LineStyle='-', Color="b");
hold on;
plot(time, thetag_target, LineWidth=2, LineStyle='--', Color="c");
ylabel('Theta-g (deg)');
xlabel('time (ms)');
legend('Theta-g', 'Theta-g Target');
title('Scissor Theta-g');
grid on;

%% Helper Functions:

function [t, index, start_index] = findsettle(time, position, target)

velA = diff(position) ./ diff(time/1000);
[~,idx] = max(abs(velA));
steady = mean(position(end-20:end));
start = mean(target(1:20));

for i = length(time):-1:idx
    if abs(position(i)-steady) > 0.5
        index = i;
        break;
    end
end

for i = 1:idx
    if abs(target(i)-start) > 0.5
        start_index = i;
        break;
    end
end

t = time(index)-time(start_index);

end