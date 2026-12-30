%% Description
% Identification of rotor and servo parameters and throttle control
% signal to generated thrust characteristic identification. Each experiment
% is described in detail in thesis and in comments below. Order of
% experiments:
% - ROTOR-PROPELLER k_f COEFF
% - ROTOR-PROPELLER w = f(u)
% - Bearing friction and cable stiffness
% - Rotor-propeller k_m (moment coeff)
% - Rotor's dynamic characteristic (K and T)
% - Servo's dynamic characteristic (K, T and Z)
%% SETUP -----------------------------------------------------------------------------------------------------
clear;
clc;
close all;
%% CONSTANTS -------------------------------------------------------------------------------------------------
g = 9.80665;    % Gravity
J = 0.00681429; % Rotational inertia of identification platform
%% Imports
thrust_test = readtable("tricopter_20260919_184350_THRUST.csv");
bearing_test = readtable("tricopter_20260919_191305_BEARING.csv");
rotation_test = readtable("tricopter_20260919_193749_ROTATION.csv");
servo_test = readtable("tricopter_20260919_220456_SERVO_BEST.csv");
%% ROTOR-PROPELLER k_f COEFF  --------------------------------------------------------------------------------
% Rotor thrust is modeled as:
% F = k_f * w^2
mass_delta = [0 24 80 168 269 400 550 730 900 1110 1340];   % [g]
thrust = mass_delta/1000*g;                                 % [N]
cmd_vs_rpm = averageRotorSpeed(thrust_test, 0.1);
cmd = cmd_vs_rpm.Throttle;                                  % [%]
rpm = cmd_vs_rpm.AverageRPM;                                % [RPM]
w = rpm*2*pi/60;
%% Quadratic fit without intercept
ftype_kf_no_intercept = fittype('kf*x^2', 'independent', 'x', 'coefficients', 'kf');

[kf_fit_no_intercept, kf_gof_no_intercept] = fit(w, thrust', ftype_kf_no_intercept, 'StartPoint', 1e-5);

kf = kf_fit_no_intercept.kf;
%% Plotting
w_x = linspace(0, max(w), 500);
figure;
scatter(w, thrust, 50, 'LineWidth', 2);
hold on;
plot(w_x, kf*w_x.^2, 'LineWidth', 2);
grid on;
xlabel('\omega [rad/s]');
ylabel('Thrust [N]');
title(sprintf('Thrust characteristic, k_f = %.4e', kf));
legend('Measurements', 'F = k_f\omega^2', 'Location', 'best');
%% Quadratic fit with intercept
ftype_w_intercept = fittype('b + kf*x^2', 'independent', 'x', 'coefficients', {'b', 'kf'});

[kf_fit_w_intercept, kf_gofw_intercept] = fit(w, thrust', ftype_w_intercept, 'StartPoint', [0, kf]);

k_f_w_intercept = kf_fit_w_intercept.kf;
intercept = kf_fit_w_intercept.b;

%% Comparison
fprintf('\nModel without intercept:\n');
fprintf('kf   = %.6e\n', kf);
fprintf('R2   = %.6f\n', kf_gof_no_intercept.rsquare);
fprintf('RMSE = %.6f N\n', kf_gof_no_intercept.rmse);

fprintf('\nModel with intercept:\n');
fprintf('b    = %.6f N\n', intercept);
fprintf('kf   = %.6e\n', k_f_w_intercept);
fprintf('R2   = %.6f\n', kf_gofw_intercept.rsquare);
fprintf('RMSE = %.6f N\n', kf_gofw_intercept.rmse);


F_no_intercept = kf * w.^2;
F_w_intercept = intercept + k_f_w_intercept * w.^2;

figure;

plot(w, thrust' - F_no_intercept, 'o-');
hold on;
plot(w, thrust' - F_w_intercept, 's-');

yline(0, '--');

grid on;
xlabel('\omega [rad/s]');
ylabel('Residual [N]');
legend('F = k_f\omega^2', 'F = b + k_f\omega^2', 'Location', 'best');
title('Thrust model residuals');
%% Table
residual = thrust' - F_no_intercept;
rel_err = 100 * residual ./ thrust';
rel_err(thrust' == 0) = NaN;

result = table(cmd(:), rpm(:), thrust(:), F_no_intercept(:), residual(:), rel_err(:), ...
    'VariableNames', {'Throttle command [%]', 'RPM', 'Measured Thrust [N]','Estimated Thrust [N]', ...
    'Residual [N]', 'Relative Error [%]'});
disp(result);
%% ROTOR-PROPELLER w = f(u) ----------------------------------------------------------------------------------
%% Fitting
% Linear
ftype_1 = fittype('a*x', 'independent', 'x', 'coefficients', 'a');

[fit1, gof1] = fit(cmd, w, ftype_1, 'StartPoint', 100);
a1 = fit1.a;

% Quadratic
ftype_2 = fittype('a*x + b*x^2', 'independent', 'x', 'coefficients', {'a', 'b'});

[fit2, gof2] = fit(cmd, w, ftype_2, 'StartPoint', [100, 0]);
a2 = fit2.a;
b2 = fit2.b;

% Cubic
ftype_3 = fittype('a*x + b*x^2 + c*x^3', 'independent', 'x', 'coefficients', {'a', 'b', 'c'});

[fit3, gof3] = fit(cmd, w, ftype_3, 'StartPoint', [100, 0, 0]);
a3 = fit3.a;
b3 = fit3.b;
c3 = fit3.c;
%% Comparison
fprintf('\nThrottle -> omega fits:\n');
fprintf('Linear:    R2 = %.6f, RMSE = %.3f rad/s\n', gof1.rsquare, gof1.rmse);

fprintf('Quadratic: R2 = %.6f, RMSE = %.3f rad/s\n', gof2.rsquare, gof2.rmse);

fprintf('Cubic:     R2 = %.6f, RMSE = %.3f rad/s\n', gof3.rsquare, gof3.rmse);

fprintf('\nLinear RMSE relative error:    %.3f', gof1.rmse/max(w)*100);
disp(' %');
fprintf('Quadratic RMSE relative error: %.3f', gof2.rmse/max(w)*100);
disp(' %');
fprintf('Cubic RMSE relative error:     %.3f', gof3.rmse/max(w)*100);
disp(' %');
%% Plotting
cmd_x = linspace(min(cmd), max(cmd), 500);

figure;
hold on;
plot(cmd_x, fit1(cmd_x), 'LineWidth', 2);
plot(cmd_x, fit2(cmd_x), 'LineWidth', 2);
plot(cmd_x, fit3(cmd_x), 'LineWidth', 2);
scatter(cmd, w, 50, 'LineWidth', 2);
grid on;
xlabel('Throttle command [%]');
ylabel('\omega [rad/s]');
title('Throttle-to-rotor-speed characteristic');
legend(sprintf('Linear f(u) = a*u (a= %.4f)', a1), ...
    sprintf('Quadratic f(u) = a*u + b*u^2 (a= %.4f, b= %.6f)', a2, b2), ...
    sprintf('Cubic f(u) = a*u + b*u^2 + c*u^3 (a= %.4f, b= %.6f, c= %.6f)', a3, b3, c3), ...
    'Measurements', 'Location', 'best');
%% Final values
a = fit3.a;
b = fit3.b;
c = fit3.c;
fprintf('\nw = f(u) = a*x + b*x^2 + c*x^3, where a= %.6f, b= %.6f, c= %.6f\n', a, b, c);
%% Bearing friction and cable stiffness ----------------------------------------------------------------------

% Model uses Columb friction model for bearing  and treats cables as spring:

% tau_bearing = -tau_C * sgn(w) - b * w

% tau_cable = -k_c * (theta - theta_0)

%  Equation of motion: J*w_dot = -tau_C*sign(w) -b*w - k_c*theta + C
%  C = k_c * theta_0

% where:
%   J       - rotational inertia of the identification base     [kg*m^2]
%   b       - viscous resistance of bearing                     [N*m*s/rad]
%   tau_C   - Coulomb friction torque                           [N*m]
%   k_c     - cable torsional stiffness                         [N*m/rad]
%   C       - constant torque offset                            [N*m]

% C is related to the unknown neutral position of the cables.

% In order to avoid noise from gyro differentiation, instead equation of motion
% is integrated. From measurements, regression matrix is created, where
% each column corresponds to one of 4 unknowns. Then, linear regression is
% performed with use of least-squares method.
%% Parameters

% Time from start to estimate gyro zero offset
bias_time = 5;                  % [s]

filter_time = 0.03;             % [s]

% Minimal angular speed for spin inclusion
peakMin = 1.2;                  % [rad/s]

% Angular speed cutoff (below this speed Columb model could misinterpret results)
omegaStop = 0.15;               % [rad/s]

% Delay after stand stops being accelerated by hand
release_delay = 0.05;           % [s]

% Avoiding considering two peaks for the same spin
min_peak_separation = 1;        % [s]

% Dismissing very short spins (surely accidental)
min_segment_duration = 0.20;    % [s]

% IMU mounted sideways, rotation along its y axis, but due to already implemented
% mapping for drone mount, y_gyro value is stored in x_gyro field
w_raw = double(bearing_test.gyro_x_meas);     %[rad/s]

%% Timestamp reconstruction
%  Measurements were done when acquisition of timestamps in us wasn't implemented yet.
%  Due to that, samples in one packet mostly contain same timestamp, but
%  due to regular acquisition, timestamps can be reconstructed.

new_packet_flag = [true; diff(bearing_test.packet_number) ~= 0];
packet_ind = find(new_packet_flag);
packet_no = double(bearing_test.packet_number(packet_ind));
packet_time = double(bearing_test.packet_timestamp_us(packet_ind)) * 1e-6;

samples_per_packet = 10;            % Defined by buffer capacity in MCU

if any(diff(packet_no) ~= 1)
    warning("Missing packets.");
end

packet_delta = diff(packet_no);
time_delta = diff(packet_time);

t_packet = median(time_delta ./ packet_delta);

% Sampling period and frequency
t_s = t_packet / samples_per_packet;
f_s = 1 / t_s;

% Reconstruction
sample_no = (double(bearing_test.packet_number) - packet_no(1)) * ...
    samples_per_packet + double(bearing_test.sample_index);
t = sample_no * t_s;

fprintf("Estimated sampling period: %.6f s\n", t_s);
fprintf("Estimated sampling rate:   %.2f Hz\n\n", f_s);
fprintf("Sampling rate fully matches IMU ODR.\n\n");
%% Bias removal
biasMask = t <= bias_time;
gyroBias = median(w_raw(biasMask));
w_unfiltered = w_raw - gyroBias;
fprintf("Estimated gyro bias: %.6f rad/s\n\n", gyroBias);
%% Filtering
Nfilter = max(1, round(filter_time / t_s));
w = movmean(w_unfiltered, Nfilter);
%% Gyro integration
theta = cumtrapz(t, w);     % [rad]
figure;
plot(t, theta);
xlabel('Time [s]');
ylabel('\theta [rad]');
title('Angular position of the identification platform');
legend('\theta(t)', 'Location', 'best');
%% Peaks finding
abs_w = abs(w);
potential_peaks = find(abs_w(2:end-1) >= abs_w(1:end-2) & abs_w(2:end-1) > abs_w(3:end)) + 1;
potential_peaks = potential_peaks(abs_w(potential_peaks) >= peakMin);

min_peak_sample_width = round(min_peak_separation/t_s);
peakIdx = [];

for i = 1:length(potential_peaks)
    current = potential_peaks(i);
    if isempty(peakIdx)
        peakIdx = current;
    elseif current - peakIdx(end) >= min_peak_sample_width
        peakIdx(end+1,1) = current;
    else
        if abs_w(current) > abs_w(peakIdx(end))
            peakIdx(end) = current;
        end
    end
end
%% Relevant segment extraction

delay_samples_width = round(release_delay/t_s);
min_segment_samples_width = round(min_segment_duration/t_s);

segments = {};
segment_sign = [];

for i = 1:length(peakIdx)
    segment_start = peakIdx(i) + delay_samples_width;
    if segment_start >= length(w)
        continue;
    end
    s = sign(w(segment_start));
    % Skip pathological case
    if s == 0 || abs(w(segment_start)) <= omegaStop
        continue;
    end
    segment_end = segment_start;
    % Continue until small speed or rotation change
    while segment_end < length(w)
        next = segment_end + 1;
        if sign(w(next)) ~= s
            break;
        end
        if abs(w(next)) <= omegaStop
            break;
        end
        segment_end = next;
    end

    if (segment_end - segment_start + 1) >= min_segment_samples_width
        segments{end+1} = (segment_start:segment_end)';
        segment_sign(end+1,1) = s;
    end
end

fprintf("Detected segments: %d\n\n", length(segments));
%% Plotting found segments
figure;
hold on;
plot(t, w, 'LineWidth', 1);

for i = 1:length(segments)
    idx = segments{i};
    plot(t(idx), w(idx), 'LineWidth', 2, 'Color', "#D95319");
end

yline(0, '--');
grid on;
xlabel('Time [s]');
ylabel('\omega [rad/s]');
title('Selected identification regions');
legend('Filtered gyroscope measurement', 'Identification regions');
%% Obtaining regression matrix

%  Original equation:

%  J*w_dot = -b*w - tau_C*sign(w) - k_c*theta + C

%  Integrated equation:

%       J*(w - w0) = -tau_C*sign(w)*t -b*(theta - theta0) -k_c*integral(theta)  + C*t
%       C = k_c * theta_0

Xall = zeros(0,4);
Yall = zeros(0,1);

for i = 1:length(segments)
    idx = segments{i};
    s = segment_sign(i);
    ts = t(idx) - t(idx(1));
    w_seg = w(idx);
    theta_seg = theta(idx);
    deltaOmega = w_seg - w_seg(1);
    deltaTheta = theta_seg - theta_seg(1);
    intTheta = cumtrapz(ts, theta_seg);
    % Regression matrix
    X = [-s*ts, -deltaTheta, -intTheta, ts];
    % LHS
    Y = J * deltaOmega;
    Xall = [Xall; X(2:end,:)];
    Yall = [Yall; Y(2:end)];
end

%% Least-squares identification
p = mldivide(Xall, Yall);       % mldivide performs least-squares identification

tau_C = p(1);   % [N*m]
b = p(2);       % [N*m*s/rad]
k_c = p(3);     % [N*m/rad]
C = p(4);       % [N*m]

% Obtained neutral cable angle
theta_neutral = C/k_c;
%% Printing obtained parameters
fprintf("b =       %.6e N*m*s/rad\n", b);
fprintf("tau_C =   %.6e N*m\n", tau_C);
fprintf("k_c =     %.6e N*m/rad\n", k_c);
fprintf("C =       %.6e N*m\n", C);
fprintf("theta_0 = %.6f rad\n\n", theta_neutral);
%% Segment reconstruction from obtained parameters
omega_model = NaN(size(w));
for i = 1:length(segments)
    idx = segments{i};
    s = segment_sign(i);
    t_seg = t(idx) - t(idx(1));
    % Initial state:
    % x(1) = theta
    % x(2) = omega
    x0 = [theta(idx(1)); w(idx(1))];
    model = @(tt, x) [x(2); (-b*x(2)-k_c*x(1)-tau_C*s+C) /J];
    [~, x_sim] = ode45(model, t_seg, x0);
    omega_model(idx) = x_sim(:,2);
end
%% Model quality
valid = ~isnan(omega_model);
residual = w(valid) - omega_model(valid);
RMSE = sqrt(mean(residual.^2));
SSE = sum(residual.^2);
SST = sum((w(valid) - mean(w(valid))).^2);
R2 = 1 - SSE/SST;
fprintf("RMSE = %.6f rad/s\n", RMSE);
fprintf("R^2  = %.6f\n\n", R2);
%% Plotting reconstructed segments along original data
figure;
hold on;

for i = 1:length(segments)
    idx = segments{i};
    plot(t(idx), w(idx), 'Color', 'blue', 'LineWidth', 1.5);
    plot(t(idx), omega_model(idx), '--', 'Color', "#D95319", 'LineWidth', 1.5);
end

grid on;
xlabel('Time [s]');
ylabel('\omega [rad/s]');
title(sprintf('Comparison of model with original data, R^2 = %.4f', R2));

legend('Measured angular speed', 'Modeled angular speed');

idx = segments{10};
figure;
hold on;
plot(t(idx), w(idx), 'Color', 'blue', 'LineWidth', 1.5);
plot(t(idx), omega_model(idx), '--', 'Color', "#D95319", 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('\omega [rad/s]');
title('Comparison of free-decay segment (measured vs modeled)');
legend('Measured angular speed', 'Modeled angular speed');
%% Obtaining bearing characteristic

%  The bearing part of the identified model is:

%  tau_bearing = -tau_C*sign(w) - b*w

w_x = linspace(-3.5, 3.5, 500)';

tau_bearing = -tau_C * sign(w_x) -b * w_x;

figure;
plot(w_x, tau_bearing, 'LineWidth', 2);
xline(0, '--');
yline(0, '--');
grid on;
xlabel('\omega [rad/s]');
ylabel('\tau_{bearing} [N m]');
title('Identified bearing kinetic-friction characteristic');
%% Rotor-propeller k_m (moment coeff) ------------------------------------------------------------------------

% Rotor aerodynamic reaction is modeled as:
% tau = k_m * w_r^2

% Equation of motion of identification platform:
%
% J*w_dot = s_r*k_m*w_r^2 - tau_C*sign(w) - b*w - k_c*theta + C_rotation
%
% C_rotation = k_c * theta_0
%
% where:
%   J           - rotational inertia of identification base       [kg*m^2]
%   w           - angular speed of identification platform        [rad/s]
%   w_r         - rotor angular speed                             [rad/s]
%   k_m         - rotor moment coefficient                        [N*m/(rad/s)^2]
%   s_r         - sign of rotor reaction torque
%   tau_C       - previously identified Coulomb friction torque   [N*m]
%   b           - previously identified viscous resistance        [N*m*s/rad]
%   k_c         - previously identified cable torsional stiffness [N*m/rad]
%   C_rotation  - cable torque offset for this measurement        [N*m]
%
% This identification experiment took place during different logging session,
% which entails that C_rotation must be identified again because identification
% platform was in different position.
%
% Similarly to the previous experiment, the equation of motion is
% integrated. First, effective driving torque is identified separately for every stable
% rotor-speed segment. Then, k_m is obtained from the relationship between
% effective torque and squared rotor angular speed.
%
% Only sections with stable RPM are considered to dismiss rotor acceleration
% torque.
%% Parameters
% Time from start to estimate gyro zero offset
bias_time_rotation = 5;              % [s]

% Gyroscope filtering
filter_time_rotation = 0.03;         % [s]

rpm_filter_width = 9;                % [samples]

% Time after throttle command change before data is considered
rpm_settle_time = 0.20;              % [s]

% Below this value static friction may become important
omegaStop_rotation = 0.15;           % [rad/s]

% Minimal usable segment duration
min_segment_duration_rotation = 0.15; % [s]

% Minimal rotor speed
rpm_min = 500;                       % [RPM]

% Rotor reaction torque produces negative platform rotation in this test
rotor_torque_sign = -1;

% Measurements for 25% throttle command contain missing packets, thus this
% value has to be excluded from the identification.
excluded_commands = 25;              % [%]
%% Measurement signals
w_raw_rotation = double(rotation_test.gyro_x_meas);          % [rad/s]
rpm_raw = double(rotation_test.rotor_2_speed_meas);           % [RPM]
cmd_rotation = double(rotation_test.rotor_2_speed_cmd);       % [%]
%% Timestamp reconstruction
new_packet_flag = [true; diff(rotation_test.packet_number) ~= 0];
packet_ind = find(new_packet_flag);
packet_no = double(rotation_test.packet_number(packet_ind));
packet_time = double(rotation_test.packet_timestamp_us(packet_ind)) * 1e-6;
samples_per_packet = 10;

if any(diff(packet_no) ~= 1)
    warning("Missing packets detected in rotation measurement.");
end

packet_delta = diff(packet_no);
time_delta = diff(packet_time);
t_packet = median(time_delta ./ packet_delta);

% Sampling period and frequency
t_s_rotation = t_packet / samples_per_packet;
f_s_rotation = 1 / t_s_rotation;

% Reconstruction
sample_no_rotation = (double(rotation_test.packet_number) - packet_no(1)) * ...
    samples_per_packet + double(rotation_test.sample_index);

t_rotation = sample_no_rotation * t_s_rotation;

fprintf("Estimated sampling period: %.6f s\n", t_s_rotation);
fprintf("Estimated sampling rate:   %.6f Hz\n\n", f_s_rotation);
%% Gyro bias removal
biasMask = t_rotation <= bias_time_rotation;
gyroBias_rotation = median(w_raw_rotation(biasMask));
w_unfiltered_rotation = w_raw_rotation - gyroBias_rotation;
fprintf("Estimated gyro bias: %.6f rad/s\n\n", gyroBias_rotation);
%% Filtering
Nfilter = max(1, round(filter_time_rotation / t_s_rotation));
w_rotation = movmean(w_unfiltered_rotation, Nfilter);
rpm_rotation = movmedian(rpm_raw, rpm_filter_width);
w_r = rpm_rotation * 2*pi/60;
%% Gyro integration
theta_rotation = cumtrapz(t_rotation, w_rotation);     % [rad]
%% Plot rotor speed and command
figure;

yyaxis left;
plot(t_rotation, rpm_rotation);
ylabel('Rotor speed [RPM]');

yyaxis right
plot(t_rotation, cmd_rotation);
ylabel('Throttle command [%]');

grid on;
xlabel('Time [s]');
title('Rotor speed during moment identification');
legend('Measured rotor speed', 'Throttle command');
%% Finding throttle switching
command_change_flag = [true; diff(cmd_rotation) ~= 0];
switch_start = find(command_change_flag);
switch_end = [switch_start(2:end)-1; length(cmd_rotation)];
%% Relevant segment extraction
rotation_segments = {};
rotation_segment_sign = [];
rotation_segment_cmd = [];

for i = 1:length(switch_start)
    current_cmd = cmd_rotation(switch_start(i));
    if current_cmd <= 0
        continue;
    end
    if any(current_cmd == excluded_commands)
        continue;
    end
    current_start = switch_start(i);
    current_end = switch_end(i);

    % Waiting until rotor RPM has settled
    local_time = ...
        t_rotation(current_start:current_end) - ...
        t_rotation(current_start);

    settled_sample = find(local_time >= rpm_settle_time, 1, 'first');

    if isempty(settled_sample)
        continue;
    end

    search_start = current_start + settled_sample - 1;
    % Search for usable moving portions
    while search_start <= current_end
        % Find first point with sufficient platform and rotor speed
        while search_start <= current_end && ...
                (abs(w_rotation(search_start)) <= omegaStop_rotation || ...
                 rpm_rotation(search_start) <= rpm_min)
            search_start = search_start + 1;
        end

        if search_start > current_end
            break;
        end

        segment_start = search_start;
        s = sign(w_rotation(segment_start));
        segment_end = segment_start;
        % Continue while platform keeps rotating in same direction,
        % angular speed stays above cutoff, packet sequence remains
        % continuous, rotor remains active
        while segment_end < current_end
            next = segment_end + 1;
            if sample_no_rotation(next) - sample_no_rotation(segment_end) ~= 1
                break;
            end

            if sign(w_rotation(next)) ~= s
                break;
            end

            if abs(w_rotation(next)) <= omegaStop_rotation
                break;
            end

            if rpm_rotation(next) <= rpm_min
                break;
            end

            segment_end = next;
        end

        segment_duration = t_rotation(segment_end) - t_rotation(segment_start);

        if segment_duration >= min_segment_duration_rotation
            rotation_segments{end+1} = (segment_start:segment_end)';
            rotation_segment_sign(end+1,1) = s;
            rotation_segment_cmd(end+1,1) = current_cmd;
        end
        search_start = segment_end + 1;
    end
end

fprintf("Detected rotation segments: %d\n\n", length(rotation_segments));
%% Plotting found segments
figure;
hold on;
plot(t_rotation, w_rotation);

for i = 1:length(rotation_segments)
    idx = rotation_segments{i};
    plot(t_rotation(idx), w_rotation(idx), 'LineWidth', 2, 'Color', "#D95319");
end

yline(0, '--');
grid on;
xlabel('Time [s]');
ylabel('\omega [rad/s]');
title('Selected rotor moment identification regions');
legend('Filtered gyroscope measurement', 'Identification regions', 'Location', 'southwest');


%% Obtaining effective torque for each segment

% Original equation:

% J*w_dot = s_r*k_m*w_r^2 - tau_C*sign(w) - b*w -k_c*theta + C_rotation

% Integrated equation:

% J*(w-w0) = s_r*k_m*integral(w_r^2) - tau_C*sign(w)*t - b*(theta-theta0) -
% k_c*integral(theta) + C_rotation*t

% Rearranged:

% J*(w-w0) + tau_C*sign(w)*t + b*(theta-theta0) + k_c*integral(theta) =
% s_r*k_m*integral(w_r^2) + C_rotation*t

% Since only sections with approximately constant rotor speed are used:

% s_r*k_m*integral(w_r^2) + C_rotation*t ~= tau_effective*t

% Therefore, first one effective torque value is identified for each
% constant-speed segment.

tau_effective = zeros(length(rotation_segments),1);
w_r_squared_mean = zeros(length(rotation_segments),1);
rpm_segment = zeros(length(rotation_segments),1);

for i = 1:length(rotation_segments)
    idx = rotation_segments{i};
    s = rotation_segment_sign(i);
    ts = t_rotation(idx) - t_rotation(idx(1));
    w_seg = w_rotation(idx);
    theta_seg = theta_rotation(idx);
    w_r_seg = w_r(idx);

    deltaOmega = w_seg - w_seg(1);
    deltaTheta = theta_seg - theta_seg(1);
    intTheta = cumtrapz(ts, theta_seg);

    Y = J * deltaOmega + tau_C * s .* ts + b * deltaTheta + k_c * intTheta;

    % For constant rotor speed:
    % Y ~= tau_effective * t

    tau_effective(i) = mldivide(ts(2:end), Y(2:end));

    w_r_squared_mean(i) = mean(w_r_seg.^2);
    rpm_segment(i) = mean(rpm_rotation(idx));
end
%% Least-squares identification

% Across all constant-speed segments:
% tau_effective = s_r*k_m*w_r^2 + C_rotation
% Unknown parameters:
% p_rotation = [k_m; C_rotation]

Xall_rotation = [rotor_torque_sign * w_r_squared_mean, ones(length(rotation_segments),1)];
Yall_rotation = tau_effective;

p_rotation = mldivide(Xall_rotation, Yall_rotation);
k_m = p_rotation(1);              % [N*m/(rad/s)^2]
C_rotation = p_rotation(2);       % [N*m]
theta_neutral_rotation = C_rotation / k_c;


%% Printing obtained parameters
fprintf("k_m =        %.6e N*m/(rad/s)^2\n", k_m);
fprintf("C_rotation = %.6e N*m\n", C_rotation);
fprintf("theta_0 =    %.6f rad\n\n", theta_neutral_rotation);
%% Plotting k_m identification
tau_model = rotor_torque_sign * k_m * w_r_squared_mean + C_rotation;

figure;
scatter(w_r_squared_mean, tau_effective, 50, 'LineWidth', 2);
hold on;
w_r_squared_x = linspace(0, max(w_r_squared_mean)*1.05, 500);

plot(w_r_squared_x, rotor_torque_sign * k_m * w_r_squared_x + C_rotation, 'LineWidth', 1.5);

grid on;
xlabel('\omega_r^2 [(rad/s)^2]');
ylabel('Effective torque [N m]');
title('Rotor moment coefficient identification');
legend('Identified segment torque', 'Linear fit', 'Location', 'best');
%% k_m fit quality

residual_km = tau_effective - tau_model;
SSE_km = sum(residual_km.^2);
SST_km = sum((tau_effective - mean(tau_effective)).^2);
R2_km = 1 - SSE_km/SST_km;
RMSE_km = sqrt(mean(residual_km.^2));
fprintf("Torque fit RMSE = %.6e N*m\n", RMSE_km);
fprintf("Torque fit R^2  = %.6f\n\n", R2_km);
%% Segment reconstruction from obtained parameters
omega_model_rotation = NaN(size(w_rotation));

for i = 1:length(rotation_segments)
    idx = rotation_segments{i};
    s = rotation_segment_sign(i);
    t_seg = t_rotation(idx) - t_rotation(idx(1));
    w_r_seg = w_r(idx);
    % Initial state:
    % x(1) = theta
    % x(2) = platform angular velocity
    x0 = [theta_rotation(idx(1)); w_rotation(idx(1))];
    w_r_fun = @(tt) interp1(t_seg, w_r_seg, tt, 'linear', 'extrap');
    model = @(tt, x) [x(2); (rotor_torque_sign * k_m * w_r_fun(tt)^2 ...
        - tau_C*s - b*x(2) - k_c*x(1) + C_rotation) / J];
    [~, x_sim] = ode45(model, t_seg, x0);
    omega_model_rotation(idx) = x_sim(:,2);
end
%% Model quality
valid = ~isnan(omega_model_rotation);
residual = w_rotation(valid) - omega_model_rotation(valid);
RMSE_rotation = sqrt(mean(residual.^2));
SSE_rotation = sum(residual.^2);
SST_rotation = sum((w_rotation(valid) - mean(w_rotation(valid))).^2);
R2_rotation = 1 - SSE_rotation/SST_rotation;
fprintf("RMSE = %.6f rad/s\n", RMSE_rotation);
fprintf("R^2  = %.6f\n\n", R2_rotation);
%% Plotting reconstructed segments along original data
figure;
hold on;
for i = 1:length(rotation_segments)
    idx = rotation_segments{i};
    plot(t_rotation(idx), w_rotation(idx), 'Color', 'blue', 'LineWidth', 1.5);
    plot(t_rotation(idx), omega_model_rotation(idx), '--', 'Color', "#D95319", 'LineWidth', 1.5);
end

grid on;
xlabel('Time [s]');
ylabel('\omega [rad/s]');
title(sprintf('Rotor Reaction Torque Model Fit, R^2 = %.4f', R2_rotation));
legend('Measured angular speed', 'Modeled angular speed');
%% Obtaining rotor moment characteristic
w_r_x = linspace(0, max(w_r), 500)';
tau_rotor = k_m * w_r_x.^2;
figure;
plot(w_r_x, tau_rotor, 'LineWidth', 2);
grid on;
xlabel('\omega_r [rad/s]');
ylabel('\tau_{rotor} [N m]');
title('Identified rotor reaction moment characteristic');
%% Rotor's dynamic characteristic (K and T) ------------------------------------------------------------------
% Rotor dynamics approximated as a first-order system
% Due to nonlinear relationship of throttle to target rpm, target rpm is chosen as input to the system.
% It's calculated from previously obtained polynominal (cubic). This way, K coefficient is expected to be
% close to 1, and main goal of identification is to obtain the time constant.
%% Parameters
rotor_static_a = fit3.a;
rotor_static_b = fit3.b;
rotor_static_c = fit3.c;

% Duration included before throttle step
pre_step_time = 0.30;              % [s]
% Duration included after throttle step
post_step_time = 1.00;             % [s]
% RPM median filtering
rpm_filter_width_dynamic = 9;
% Minimal throttle change to consider as identification step
min_step_size = 5;                 % [%]
% Minimal throttle considered during identification
min_command_dynamic = 5;           % [%]
%% Measurement signals
rpm_raw_dynamic = double(thrust_test.rotor_2_speed_meas);     % [RPM]
cmd_dynamic = double(thrust_test.rotor_2_speed_cmd);          % [%]
%% Timestamp reconstruction
new_packet_flag = [true; diff(thrust_test.packet_number) ~= 0];
packet_ind = find(new_packet_flag);
packet_no = double(thrust_test.packet_number(packet_ind));
packet_time = double(thrust_test.packet_timestamp_us(packet_ind)) * 1e-6;
samples_per_packet = 10;

if any(diff(packet_no) ~= 1)
    warning("Missing packets detected in rotor dynamic measurement.");
end

packet_delta = diff(packet_no);
time_delta = diff(packet_time);
t_packet = median(time_delta ./ packet_delta);

% Sampling period and frequency
t_s_dynamic = t_packet / samples_per_packet;

f_s_dynamic = 1 / t_s_dynamic;


% Reconstruction
sample_no_dynamic = (double(thrust_test.packet_number) - packet_no(1)) * samples_per_packet + ...
    double(thrust_test.sample_index);

t_dynamic = ...
    sample_no_dynamic * t_s_dynamic;

fprintf("Estimated sampling period: %.6f s\n", t_s_dynamic);
fprintf("Estimated sampling rate:   %.6f Hz\n\n", f_s_dynamic);
%% Filtering and unit conversion
rpm_dynamic = movmedian(rpm_raw_dynamic, rpm_filter_width_dynamic);
w_dynamic = rpm_dynamic * 2*pi/60;
%% Target rotor speed from static characteristic
w_target_dynamic = rotor_static_a * cmd_dynamic + rotor_static_b * cmd_dynamic.^2 + ...
    rotor_static_c * cmd_dynamic.^3;          % [rad/s]
%% Plotting complete experiment
figure;
hold on;
plot(t_dynamic, w_dynamic, 'LineWidth', 2);
plot(t_dynamic, w_target_dynamic, 'LineWidth', 2);
grid on;
xlabel('Time [s]');
ylabel('\omega_r [rad/s]');
title('Rotor dynamic identification experiment');
legend('Measured rotor speed', 'Target rotor speed');
%% Finding throttle steps
command_change_idx = find(diff(cmd_dynamic) ~= 0) + 1;
step_size = cmd_dynamic(command_change_idx) - cmd_dynamic(command_change_idx - 1);
valid_step = abs(step_size) >= min_step_size;
command_change_idx = command_change_idx(valid_step);
step_size = step_size(valid_step);
fprintf("Detected throttle steps: %d\n\n", length(command_change_idx));
%% Relevant step extraction
pre_step_samples = round(pre_step_time / t_s_dynamic);
post_step_samples = round(post_step_time / t_s_dynamic);

dynamic_segments = {};
dynamic_step_start = [];
dynamic_u0 = [];
dynamic_u1 = [];

for i = 1:length(command_change_idx)
    step_idx = command_change_idx(i);
    u0 = cmd_dynamic(step_idx - 1);
    u1 = cmd_dynamic(step_idx);

    if min(u0, u1) < min_command_dynamic
        continue;
    end

    segment_start = step_idx - pre_step_samples;
    segment_end = step_idx + post_step_samples;

    if segment_start < 1 || ...
            segment_end > length(t_dynamic)
        continue;
    end

    next_change = command_change_idx(command_change_idx > step_idx);

    if ~isempty(next_change)
        if next_change(1) <= segment_end
            segment_end = next_change(1) - 1;
        end
    end

    sample_diff = diff(sample_no_dynamic(segment_start:segment_end));

    if any(sample_diff ~= 1)
        warning("Step %.0f -> %.0f %% contains missing samples and was skipped.", u0, u1);
        continue;
    end

    dynamic_segments{end+1} = (segment_start:segment_end)';
    dynamic_step_start(end+1,1) = step_idx;
    dynamic_u0(end+1,1) = u0;
    dynamic_u1(end+1,1) = u1;
end

fprintf("Usable dynamic steps: %d\n\n", length(dynamic_segments));
%% Plotting selected steps
figure;
hold on;
plot(t_dynamic, w_dynamic, 'LineWidth', 1);

for i = 1:length(dynamic_segments)
    idx = dynamic_segments{i};
    plot(t_dynamic(idx), w_dynamic(idx), 'LineWidth', 2, 'Color', "#D95319");
end

grid on;
xlabel('Time [s]');
ylabel('\omega_r [rad/s]');
title('Selected rotor dynamic identification regions');
legend('Measured rotor speed', 'Identification regions');
%% Identification of individual steps
n_steps = length(dynamic_segments);
K_step = zeros(n_steps,1);
T_step = zeros(n_steps,1);
RMSE_step = zeros(n_steps,1);
R2_step = zeros(n_steps,1);
w0_step = zeros(n_steps,1);
w1_step = zeros(n_steps,1);
dynamic_models = cell(n_steps,1);

for i = 1:n_steps
    idx = dynamic_segments{i};
    step_idx_global = dynamic_step_start(i);
    step_idx_local = find(idx == step_idx_global, 1);
    % Local time
    t_seg = t_dynamic(idx) - t_dynamic(idx(1));
    % Local input and output signals
    w_target_seg = w_target_dynamic(idx);
    w_seg = w_dynamic(idx);
    % Operating-point values before step
    pre_idx = 1:(step_idx_local - 1);
    w_target_0 = mean(w_target_seg(pre_idx));
    w0 = mean(w_seg(pre_idx));
    % Approximate final measured rotor speed
    final_samples = max(1, round(0.20 / t_s_dynamic));
    final_idx = max(1, length(w_seg)-final_samples+1):length(w_seg);
    w1 = mean(w_seg(final_idx));
    w0_step(i) = w0;
    w1_step(i) = w1;
    w_target_dev = w_target_seg - w_target_0;
    w_dev = w_seg - w0;
    % Preparing identification data (tfest performs fitting)
    data_step = iddata(w_dev, w_target_dev, t_s_dynamic);
    sys_step = tfest(data_step, 1, 0);
    dynamic_models{i} = sys_step;
    K_step(i) = dcgain(sys_step);
    system_pole = pole(sys_step);
    T_step(i) = -1 / real(system_pole(1));
    % Model reconstruction
    w_model_dev = lsim(sys_step, w_target_dev, t_seg);
    w_model = w_model_dev + w0;
    % Model quality
    residual = w_seg - w_model;
    RMSE_step(i) = sqrt(mean(residual.^2));
    SSE = sum(residual.^2);
    SST = sum((w_seg - mean(w_seg)).^2);
    R2_step(i) = 1 - SSE/SST;
end
%% Results table
dynamic_results = table(dynamic_u0, dynamic_u1, w0_step, w1_step, K_step, T_step, RMSE_step, R2_step, ...
    'VariableNames', {'ThrottleInitial', 'ThrottleFinal', 'OmegaInitial', 'OmegaFinal', 'K', 'T', ...
    'RMSE', 'R2'});

disp(dynamic_results);
%% Plotting identified time constants
figure;
plot(1:n_steps, T_step, 'o-', 'LineWidth', 1.5);
grid on;
xlabel('Identification step');
ylabel('T [s]');
title('Rotor time constant for individual throttle steps');
%% Plotting identified gains
figure;
plot(1:n_steps, K_step, 'o-', 'LineWidth', 1.5);
yline(1, '--');
grid on;
xlabel('Identification step');
ylabel('K [-]');
title('Rotor dynamic gain for individual throttle steps');
%% Plotting measured and modeled responses
for i = 1:n_steps
    idx = dynamic_segments{i};
    step_idx_global = dynamic_step_start(i);
    step_idx_local = find(idx == step_idx_global, 1);
    t_seg = t_dynamic(idx) - t_dynamic(idx(1));
    w_target_seg = w_target_dynamic(idx);
    w_seg = w_dynamic(idx);
    pre_idx = 1:(step_idx_local - 1);
    w_target_0 = mean(w_target_seg(pre_idx));
    w0 = mean(w_seg(pre_idx));
    w_target_dev = w_target_seg - w_target_0;
    w_model_dev = lsim(dynamic_models{i}, w_target_dev, t_seg);
    w_model = w_model_dev + w0;

    figure;
    hold on;
    plot(t_seg, w_seg, 'Color', 'blue', 'LineWidth', 1.5);
    plot(t_seg, w_model, '--', 'LineWidth', 1.5);
    plot(t_seg, w_target_seg, ':', 'LineWidth', 1.2);
    xline(t_seg(step_idx_local), '--');

    grid on;
    xlabel('Time [s]');
    ylabel('\omega_r [rad/s]');
    title(sprintf( 'Rotor dynamic response %.0f %% -> %.0f %%, T = %.4f s, R^2 = %.4f', dynamic_u0(i), ...
        dynamic_u1(i), T_step(i), R2_step(i)));
    legend('Measured rotor speed', 'First-order model', 'Target rotor speed', 'Throttle step');
end
%% Final K and T values
K_rotor = mean(dynamic_results.K);
T_rotor = mean(dynamic_results.T);

K_rotor_std = std(dynamic_results.K);
T_rotor_std = std(dynamic_results.T);

fprintf("\nObtained rotor parameters:\nK: %.6f\nT: %.6f\nK_std: %.6f\nT_std: %.6f\n", ...
    K_rotor, T_rotor, K_rotor_std, T_rotor_std);
%% Servo's dynamic characteristic (K, T and Z) ---------------------------------------------------------------
% Servo dynamics modeled as second-order system.
%% Parameters
% Duration included before servo command change
pre_step_time_servo = 0.20;           % [s]
% Duration included after servo command change
post_step_time_servo = 1.00;          % [s]
% Minimal command change considered as identification step
min_servo_step = 0.10;                % [rad]
%% Measurement signals
servo_cmd = double(servo_test.servo_angle_cmd);     % [rad]
% IMU was mounted so servo rotation is measured mainly around gyro y axis
servo_w_raw = double(servo_test.gyro_y_meas);       % [rad/s]
%% Timestamp reconstruction

new_packet_flag = [true; diff(servo_test.packet_number) ~= 0];
packet_ind = find(new_packet_flag);
packet_no = double(servo_test.packet_number(packet_ind));
packet_time = double(servo_test.packet_timestamp_us(packet_ind)) * 1e-6;
samples_per_packet = 10;

if any(diff(packet_no) ~= 1)
    warning("Missing packets detected in servo measurement.");
end

packet_delta = diff(packet_no);
time_delta = diff(packet_time);
t_packet = median(time_delta ./ packet_delta);

% Sampling period and frequency
t_s_servo = t_packet / samples_per_packet;
f_s_servo = 1 / t_s_servo;

% Reconstruction
sample_no_servo = (double(servo_test.packet_number) - packet_no(1)) * samples_per_packet + ...
    double(servo_test.sample_index);

t_servo = sample_no_servo * t_s_servo;

fprintf("Estimated sampling period: %.6f s\n", t_s_servo);
fprintf("Estimated sampling rate:   %.2f Hz\n\n", f_s_servo);
%% Finding servo command steps
servo_step_idx = find(abs(diff(servo_cmd)) >= min_servo_step) + 1;

fprintf("Detected servo steps: %d\n\n", length(servo_step_idx));
%% Relevant step extraction
pre_step_samples_servo = round(pre_step_time_servo / t_s_servo);

post_step_samples_servo = round(post_step_time_servo / t_s_servo);

servo_segments = {};
servo_step_start = [];
servo_u0 = [];
servo_u1 = [];

for i = 1:length(servo_step_idx)
    step_idx = servo_step_idx(i);
    segment_start = step_idx - pre_step_samples_servo;
    segment_end = step_idx + post_step_samples_servo;

    if segment_start < 1 || segment_end > length(t_servo)
        continue;
    end

    next_step = servo_step_idx(servo_step_idx > step_idx);

    if ~isempty(next_step)
        if next_step(1) <= segment_end
            segment_end = next_step(1) - 1;
        end
    end

    sample_diff = diff(sample_no_servo(segment_start:segment_end));

    if any(sample_diff ~= 1)
        warning("Servo step %.3f -> %.3f rad contains missing samples and was skipped.", ...
            servo_cmd(step_idx-1), servo_cmd(step_idx));
        continue;
    end

    servo_segments{end+1} = (segment_start:segment_end)';
    servo_step_start(end+1,1) = step_idx;
    servo_u0(end+1,1) = servo_cmd(step_idx-1);
    servo_u1(end+1,1) = servo_cmd(step_idx);
end

fprintf("Usable servo steps: %d\n\n", length(servo_segments));
%% Plotting selected servo identification regions

% Gyroscope bias estimation from pre-step measurements
servo_bias = zeros(length(servo_segments),1);

for i = 1:length(servo_segments)
    idx = servo_segments{i};
    pre_idx = idx(idx < servo_step_start(i));
    servo_bias(i) = median(servo_w_raw(pre_idx));
end

% Angular position reconstruction
servo_w = servo_w_raw - median(servo_bias);
servo_angle = cumtrapz(t_servo, servo_w);

% Plotting
figure;
hold on;

plot(t_servo, servo_angle, 'LineWidth', 1);

for i = 1:length(servo_segments)
    idx = servo_segments{i};
    plot(t_servo(idx), servo_angle(idx), ...
        'LineWidth', 2, 'Color', "#D95319");
end

grid on;
xlabel('Time [s]');
ylabel('\alpha [rad]');
title('Selected servo dynamic identification regions');
legend('Reconstructed servo angle', 'Identification regions');
%% Individual step identification
n_servo_steps = length(servo_segments);
K_servo_step = zeros(n_servo_steps,1);
wn_servo_step = zeros(n_servo_steps,1);
T_servo_step = zeros(n_servo_steps,1);
zeta_servo_step = zeros(n_servo_steps,1);
RMSE_servo_step = zeros(n_servo_steps,1);
R2_servo_step = zeros(n_servo_steps,1);
servo_models = cell(n_servo_steps,1);
servo_data = cell(n_servo_steps,1);
servo_theta = cell(n_servo_steps,1);

for i = 1:n_servo_steps
    idx = servo_segments{i};
    step_idx_global = servo_step_start(i);
    step_idx_local = find(idx == step_idx_global, 1);
    % Local signals
    t_seg = t_servo(idx) - t_servo(idx(1));
    cmd_seg = servo_cmd(idx);
    w_seg_raw = servo_w_raw(idx);
    % Gyro bias estimation
    pre_idx = 1:(step_idx_local-1);
    gyro_bias = median(w_seg_raw(pre_idx));
    w_seg = w_seg_raw - gyro_bias;
    % Servo angle reconstruction
    theta_seg = cumtrapz(t_seg, w_seg);
    % Remove integration offset
    theta_0 = mean(theta_seg(pre_idx));
    theta_dev = theta_seg - theta_0;
    % Command deviation
    cmd_0 = mean(cmd_seg(pre_idx));
    cmd_dev = cmd_seg - cmd_0;
    servo_theta{i} = theta_dev;
    % Preparing identification data
    data_step = iddata(theta_dev, cmd_dev, t_s_servo);
    servo_data{i} = data_step;
    % tfest fitting
    sys_step = tfest(data_step, 2, 0);
    servo_models{i} = sys_step;
    % Obtaining K, T and Z
    K_servo_step(i) = dcgain(sys_step);
    [~, denominator] = tfdata(sys_step, 'v');
    denominator = denominator / denominator(1);
    wn_servo_step(i) = sqrt(denominator(3));
    zeta_servo_step(i) = denominator(2) / (2 * wn_servo_step(i));
    T_servo_step(i) = 1 / wn_servo_step(i);
    % Model reconstruction
    theta_model = lsim(sys_step, cmd_dev, t_seg);
    % Model quality
    residual = theta_dev - theta_model;
    RMSE_servo_step(i) = sqrt(mean(residual.^2));
    SSE = sum(residual.^2);
    SST = sum((theta_dev - mean(theta_dev)).^2);
    R2_servo_step(i) = 1 - SSE/SST;
end

%% Individual identification results
servo_results = table(servo_u0, servo_u1, K_servo_step, wn_servo_step, T_servo_step, zeta_servo_step, ...
    RMSE_servo_step, R2_servo_step, 'VariableNames', {'AngleInitial', 'AngleFinal', 'K', 'wn', 'T', 'zeta', ...
    'RMSE', 'R2'});
disp(servo_results);
%% Plot individual response
figure;
hold on;
plot(t_seg, theta_dev, 'LineWidth', 1.5);
plot(t_seg, theta_model, '--', 'LineWidth', 1.5);
plot(t_seg, cmd_dev, ':', 'LineWidth', 1.2);
xline(t_seg(step_idx_local), '--');
grid on;
xlabel('Time [s]');
ylabel('Servo angle change [rad]');
title(sprintf('Servo response %.3f -> %.3f rad, T = %.4f, Z = %.4f, R2 = %.4f', servo_u0(i), servo_u1(i), T_servo_step(i), zeta_servo_step(i), R2_servo_step(i)));
legend('Measured servo angle', 'Second-order model', 'Commanded angle', 'Command step');
%% Servo identification results table
servo_results = table(servo_u0, servo_u1, K_servo_step, T_servo_step, zeta_servo_step, RMSE_servo_step, ...
    R2_servo_step, 'VariableNames', {'AngleInitial', 'AngleFinal', 'K', 'T', 'Z', 'RMSE', 'R2'});

disp(servo_results);
%% Final K, T and Z values
K_servo = mean(servo_results.K);
T_servo = mean(servo_results.T);
Z_servo = mean(servo_results.Z);

K_servo_std = std(servo_results.K);
T_servo_std = std(servo_results.T);
Z_servo_std = std(servo_results.Z);

fprintf("\nObtained servo parameters:\nK: %.6f\nT: %.6f\nZ: %.6f\nK_std: %.6f\nT_std: %.6f\nZ_std: %.6f\n", ...
    K_servo, T_servo, Z_servo, ...
    K_servo_std, T_servo_std, Z_servo_std);
%% Plotting parameters obtained for individual steps
figure;
plot(1:n_servo_steps, T_servo_step, 'o-', 'LineWidth', 1.5);
yline(T_servo, '--');
grid on;
xlabel('Identification step');
ylabel('T [s]');
title('Servo Characteristic Time for Individual Steps');
legend('Individual steps', 'Common model');

figure;
plot(1:n_servo_steps, zeta_servo_step, 'o-', 'LineWidth', 1.5);
yline(Z_servo, '--');
grid on;
xlabel('Identification step');
ylabel('\zeta [-]');
title('Servo Damping Ratio for Individual Steps');
legend('Individual steps', 'Common model');

figure;
plot(1:n_servo_steps, K_servo_step, 'o-', 'LineWidth', 1.5);
yline(K_servo, '--');
grid on;
xlabel('Identification step');
ylabel('K [-]');
title('Servo Static Gain for Individual Steps');
legend('Individual steps', 'Common model');
%% Final identified model parameters

identified_params.k_f = kf;
identified_params.k_m = k_m;

identified_params.a = rotor_static_a;
identified_params.b = rotor_static_b;
identified_params.c = rotor_static_c;

identified_params.K_rotor = K_rotor;
identified_params.T_rotor = T_rotor;

identified_params.K_servo = K_servo;
identified_params.T_servo = T_servo;
identified_params.Z_servo = Z_servo;

disp(identified_params);
%% Functions
function result = averageRotorSpeed(data, trimFraction)

    cmd  = data.rotor_2_speed_cmd;
    rpm  = data.rotor_2_speed_meas;

    sectionStart = [1; find(diff(cmd) ~= 0) + 1];
    sectionEnd = [sectionStart(2:end) - 1; length(cmd)];

    sectionCmd = [];
    sectionRPM = [];
    sectionSamples = [];

    for i = 1:length(sectionStart)

        idxStart = sectionStart(i);
        idxEnd   = sectionEnd(i);

        N = idxEnd - idxStart + 1;
        Ntrim = floor(N * trimFraction);

        stableStart = idxStart + Ntrim;
        stableEnd   = idxEnd   - Ntrim;

        if stableStart > stableEnd
            continue;
        end

        stableRPM = rpm(stableStart:stableEnd);

        stableRPM = stableRPM(~isnan(stableRPM));

        if isempty(stableRPM)
            continue;
        end

        sectionCmd(end+1,1) = cmd(idxStart);
        sectionRPM(end+1,1) = mean(stableRPM);
        sectionSamples(end+1,1) = length(stableRPM);

    end

    uniqueCmd = unique(sectionCmd);

    avgRPM = zeros(size(uniqueCmd));
    stdRPM = zeros(size(uniqueCmd));
    numSections = zeros(size(uniqueCmd));

    for i = 1:length(uniqueCmd)

        mask = sectionCmd == uniqueCmd(i);

        avgRPM(i) = mean(sectionRPM(mask));
        stdRPM(i) = std(sectionRPM(mask));
        numSections(i) = sum(mask);

    end

    result = table(uniqueCmd, avgRPM, stdRPM, numSections, ...
        'VariableNames', { ...
        'Throttle', ...
        'AverageRPM', ...
        'StdRPM', ...
        'NumSections' ...
        });
end
%% SANDBOX
