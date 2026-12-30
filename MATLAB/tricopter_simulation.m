%% Description
% Tricopter simulation in open loop and closed loop configuration with
% feed-forward PD controller tracking parametric trajectories and
% rotor speed PI controllers.
% Position mode tracks position and yaw; attitude mode tracks orientation
% and optionally altitude.
% Closed-loop controller execution is discrete; the model is continuous.
% Run the nonlinear model generation script before running this script.
%% Importing parameters
if ~exist('model_params','var') || ~isstruct(model_params)
    error('Run the nonlinear model generation script first.');
end
model_params_ = model_params;
%% General simulation settings
control_targets_step = 0.01;
controller_step = 0.01;
rotor_feedback_step = controller_step;
odeOptions = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',control_targets_step);
tEnd = 30;
t_eval = 0:control_targets_step:tEnd;
model_name = 'nl_model';
%% Simulation choice
% Mode choices:
%   - open loop ("open")
%   - closed loop w/PD controller ("closedPD")

mode = "closedPD";
%% Specific simulation settings
%%% Open loop
% X0 setting

% For hover
X0_OL = X_eq_analytic;
U0_OL = U_eq_analytic;

%%% Closed loop (PD controller) settings
% Position and attitude gains used in the free-flight simulations
P_pos = [1; 1; 1];
D_pos = [1.5; 1.5; 1.5];

P_att = [1; 1; 1];
D_att = [0.5; 0.5; 0.5];

% Attitude gains used during the STM32 experiments
%P_att = [0.8; 0.8; 0.6];
%D_att = [0.7; 0.7; 0.5];

PID_params = [P_pos; D_pos; P_att; D_att];

% Controller configuration
model_params_.use_wrapped_yaw = true;
model_params_.use_moment_limits = true;
model_params_.M_max = [0.30; 0.40; 0.60];           % [Nm]
model_params_.use_altitude_feedback = true;         % Attitude mode
model_params_.use_attitude_safety_limits = false;
model_params_.min_vertical_projection = 0.50;
model_params_.max_setpoint_tilt = deg2rad(45);
model_params_.thrust_scale = 1.0;

% Rotor speed control (STM32 gains and limits)
model_params_.use_rotor_PI = true;
model_params_.use_throttle_slew = true;
model_params_.speed_Kp = 0.030;
model_params_.speed_Ki = 0.120;
model_params_.speed_I_max = 25.0;
model_params_.throttle_slew_rate = 50.0;

% Maximum steady-state rotor thrust within the identified command range
u_max = model_params_.u_rotor_max_val;
model_params_.omega_max = model_params_.K_rotor_val * ( ...
    model_params_.a_coeff_val*u_max + model_params_.b_coeff_val*u_max^2 + ...
    model_params_.c_coeff_val*u_max^3);
model_params_.F_max = model_params_.k_f_val*model_params_.omega_max^2;

if ~isfinite(model_params_.thrust_scale) || model_params_.thrust_scale < 0 || model_params_.thrust_scale > 1
    error('Thrust scale must be in the range [0, 1].');
end

% Chosen trajectory
% Available trajectories:
%   - "Hover"
%   - "Hover fall test"
%   - "Hover recovery"
%   - "Circle"
%   - "Eight"
%   - "Spiral"
%   - "Attitude"
%   - "Barrel"

trajectory = "Hover recovery";

% Starting states (overridden for fall and recovery tests):
%   - all states equal zero ("zero")
%   - states for equilibrium point ("eq")

starting_states = "eq";
z0 = 1;
%% Results settings
save_results = true;
save_figures = true;
root_directory = fileparts(mfilename('fullpath'));
results_directory = fullfile(root_directory, 'Simulation_results');

% Spatial trajectory
spatial_plot = "auto";            % "auto", "on" or "off"
spatial_margin = 1.0;
spatial_relative_margin = 0.10;
metric_digits = 4;

% Settling criteria for constant hover references
settling_pos_tol = 0.05;     % [m]
settling_att_tol = 2;        % [deg]
settling_min_duration = 2;   % [s]
%% End of config
%% Importing model
if ~exist(model_name,'var')
    error('%s not found', model_name)
else
    model = eval(model_name);
end
%% Trajectory selection for closedPD
if mode == "closedPD"
    switch trajectory
        case {"Hover", "Hover recovery"}
            [t_stamp, targets_t, control_mode_t] = hover(t_eval);
        case "Hover fall test"
            [t_stamp, targets_t, control_mode_t] = hover(t_eval);
        case "Circle"
            [t_stamp, targets_t, control_mode_t] = circle(t_eval);
        case "Eight"
            [t_stamp, targets_t, control_mode_t] = eight(t_eval);
        case "Spiral"
            [t_stamp, targets_t, control_mode_t] = spiral(t_eval);
        case "Attitude"
            [t_stamp, targets_t, control_mode_t] = attitude(t_eval, model_params_);
        case "Barrel"
            [t_stamp, targets_t, control_mode_t] = barrel(t_eval, model_params_);
        otherwise
            error("Invalid choice.")
    end
    % Validate attitude-mode references when using the experimental safety limits
    if model_params_.use_attitude_safety_limits
        att_idx = control_mode_t == 1;
        roll_d = targets_t(10,att_idx);
        pitch_d = targets_t(11,att_idx);
        if any(abs(roll_d) > model_params_.max_setpoint_tilt | ...
               abs(pitch_d) > model_params_.max_setpoint_tilt | ...
               cos(roll_d).*cos(pitch_d) < model_params_.min_vertical_projection)
            error('Attitude reference exceeds the experimental safety limits.');
        end
    end
    %% Starting states setup for closedPD
    switch starting_states
        case "zero"
            X0_CL_PD = zeros(17,1);
        case "eq"
            X0_CL_PD = X_eq_analytic;
        otherwise
            error("Invalid choice.")
    end

    if trajectory == "Hover fall test"
        X0_CL_PD = zeros(17,1);
    end
    X0_CL_PD(3) = z0;

    if trajectory == "Hover recovery"
        X0_CL_PD = X_eq_analytic;
        X0_CL_PD(1:3) = [0.5; -0.5; z0 + 0.5];
        X0_CL_PD(4:6) = X_eq_analytic(4:6) + deg2rad([10; -10; 20]);
    end
else
    trajectory = "Open loop";
    t_stamp = [];
    targets_t = [];
    control_mode_t = [];
end
%% Simulation
switch mode
    case "open"
        disp("Open loop simulation")
        [t_sol, X_sol] = ode45(@(t, X) model(t, X, U0_OL), [0 tEnd], X0_OL, odeOptions);
        % Constant commands in open loop
        t_U = t_sol(1:end-1);
        U_sol = repmat(U0_OL.', length(t_U), 1);
        omega_cmd_sol = [];  % No rotor speed reference in open loop
    case "closedPD"
        [t_sol, X_sol, t_U, U_sol, omega_cmd_sol] = tricopterClosedLoop( ...
            model, tEnd, X0_CL_PD, t_stamp, targets_t, control_mode_t, ...
            PID_params, model_params_, controller_step, rotor_feedback_step, odeOptions);
    otherwise
        error("Invalid choice.")
end
%% Simulation results
params = model_params_;
result_name = regexprep(char(trajectory), '[^a-zA-Z0-9_-]+', '_');
result_folder = fullfile(results_directory, result_name);
if (save_results || save_figures) && ~exist(result_folder,'dir')
    mkdir(result_folder);
end

[tracking_summary, metrics, reference_data] = evaluateResults( ...
    t_sol, X_sol, t_stamp, targets_t, control_mode_t, t_U, U_sol, ...
    omega_cmd_sol, params, trajectory, X_eq_analytic, controller_step, ...
    settling_pos_tol, settling_att_tol, settling_min_duration);

format shortG
if ~isempty(tracking_summary)
    disp(roundedMetrics(tracking_summary,metric_digits));
end
if ~isempty(metrics.tracking)
    disp(roundedMetrics(metrics.tracking,metric_digits));
end
disp(roundedMetrics(metrics.actuators,metric_digits));
if ~isempty(metrics.settling)
    disp(roundedMetrics(metrics.settling,metric_digits));
end
disp(roundedMetrics(struct2table(metrics.servo),metric_digits));

if save_results
    save(fullfile(result_folder, [result_name '.mat']), ...
        'trajectory', 'mode', 'starting_states', 'z0', 'tEnd', ...
        't_sol', 'X_sol', 't_stamp', 'targets_t', 'control_mode_t', ...
        't_U', 'U_sol', 'omega_cmd_sol', 'PID_params', 'params', ...
        'model_params_', 'controller_step', 'control_targets_step', ...
        'rotor_feedback_step', 'odeOptions', 'X_eq_analytic', 'U_eq_analytic', ...
        'tracking_summary', 'metrics', 'reference_data', ...
        'settling_pos_tol', 'settling_att_tol', 'settling_min_duration');
    if ~isempty(metrics.tracking)
        writetable(roundedMetrics(metrics.tracking,metric_digits),fullfile(result_folder,[result_name '_Tracking_metrics.csv']));
    end
    writetable(roundedMetrics(metrics.actuators,metric_digits),fullfile(result_folder,[result_name '_Rotor_metrics.csv']));
    writetable(roundedMetrics(struct2table(metrics.servo),metric_digits),fullfile(result_folder,[result_name '_Servo_metrics.csv']));
    if ~isempty(metrics.settling)
        writetable(roundedMetrics(metrics.settling,metric_digits),fullfile(result_folder,[result_name '_Settling_times.csv']));
    end
end
%% Plotting results
plotResults(t_sol, X_sol, t_U, U_sol, omega_cmd_sol, reference_data, ...
    params, result_folder, result_name, save_figures, spatial_plot, ...
    spatial_margin, spatial_relative_margin);

if save_results || save_figures
    fprintf('Results saved in: %s\n', result_folder);
end
%% Functions
function [tracking_summary, metrics, ref] = evaluateResults( ...
    t, X, t_stamp, targets_t, control_mode_t, t_U, U, omega_cmd, params, ...
    trajectory, X_eq, controller_step, pos_tol, att_tol, min_duration)

    tracking_summary = table();
    metrics.tracking = table();
    metrics.settling = table();
    ref = struct('t',[],'position',[],'angles',[],'pos_error',[], ...
        'angle_error_deg',[],'position_mode',[],'attitude_mode',[],'altitude_tracked',[], ...
        'hover_equilibrium_angles',[]);

    % Tracking errors on the uniform reference time grid
    if ~isempty(t_stamp)
        ref.t = t_stamp(:);
        ref.position = targets_t(1:3,:).';
        ref.angles = targets_t(10:12,:).';
        ref.position_mode = control_mode_t(:) == 0;
        ref.attitude_mode = control_mode_t(:) == 1;
        ref.altitude_tracked = ref.position_mode | ...
            (ref.attitude_mode & params.use_altitude_feedback);

        X_ref_grid = interp1(t, X, ref.t, 'linear');
        ref.pos_error = X_ref_grid(:,1:3) - ref.position;
        angle_difference = X_ref_grid(:,4:6) - ref.angles;
        ref.angle_error_deg = rad2deg(atan2(sin(angle_difference),cos(angle_difference)));

        % Roll and pitch are not independent reference inputs in position mode
        ref.angle_error_deg(ref.position_mode,1:2) = NaN;
        ref.pos_error(ref.attitude_mode,1:2) = NaN;
        ref.pos_error(~ref.altitude_tracked,3) = NaN;

        pos_norm = vecnorm(ref.pos_error,2,2);
        pos_norm(~ref.position_mode) = NaN;
        metrics.tracking = [ ...
            errorMetrics("Position norm", "m", ref.t, pos_norm); ...
            errorMetrics("x", "m", ref.t, ref.pos_error(:,1)); ...
            errorMetrics("y", "m", ref.t, ref.pos_error(:,2)); ...
            errorMetrics("Altitude", "m", ref.t, ref.pos_error(:,3)); ...
            errorMetrics("Roll", "deg", ref.t, ref.angle_error_deg(:,1)); ...
            errorMetrics("Pitch", "deg", ref.t, ref.angle_error_deg(:,2)); ...
            errorMetrics("Yaw reference", "deg", ref.t, ref.angle_error_deg(:,3))];

        if all(ref.position_mode)
            RMSE_m = sqrt(mean(pos_norm.^2));
            RMSE_after_5s_m = sqrt(mean(pos_norm(ref.t >= 5).^2));
            Max_error_m = max(pos_norm);
            tracking_summary = table(RMSE_m, RMSE_after_5s_m, Max_error_m);
        end

        if any(trajectory == ["Hover", "Hover recovery", "Hover fall test"])
            ref.hover_equilibrium_angles = X_eq(4:6).';
            attitude_eq = X_ref_grid(:,4:6) - ref.hover_equilibrium_angles;
            attitude_eq = rad2deg(atan2(sin(attitude_eq),cos(attitude_eq)));
            metrics.tracking = [metrics.tracking; ...
                errorMetrics("Roll relative to equilibrium", "deg", ref.t, attitude_eq(:,1)); ...
                errorMetrics("Pitch relative to equilibrium", "deg", ref.t, attitude_eq(:,2))];
            pos_in_band = pos_norm <= pos_tol;
            att_in_band = all(abs(attitude_eq) <= att_tol,2);
            Quantity = ["Position"; "Attitude relative to equilibrium"; "Combined"];
            Settling_time_s = [settlingTime(ref.t,pos_in_band,min_duration); ...
                settlingTime(ref.t,att_in_band,min_duration); ...
                settlingTime(ref.t,pos_in_band & att_in_band,min_duration)];
            metrics.settling = table(Quantity,Settling_time_s);
        end
    end

    % Omit quantities without an applicable reference
    if ~isempty(metrics.tracking)
        metrics.tracking = metrics.tracking(isfinite(metrics.tracking.RMSE),:);
    end

    % Actuator operating ranges and time at command bounds
    hold_time = diff([t_U(:); t(end)]);
    rotor_names = ["Rotor 1"; "Rotor 2"; "Rotor 3"];
    tol = 1e-6;
    Min_speed_rad_s = min(X(:,13:15),[],1).';
    Max_speed_rad_s = max(X(:,13:15),[],1).';
    Min_throttle_pct = min(U(:,1:3),[],1).';
    Max_throttle_pct = max(U(:,1:3),[],1).';
    At_min_pct_time = (100*sum(hold_time.*(U(:,1:3) <= params.u_rotor_min_val+tol),1)/sum(hold_time)).';
    At_max_pct_time = (100*sum(hold_time.*(U(:,1:3) >= params.u_rotor_max_val-tol),1)/sum(hold_time)).';
    Speed_RMSE_rad_s = nan(3,1);
    Speed_max_error_rad_s = nan(3,1);
    if ~isempty(omega_cmd)
        speed_error = interp1(t,X(:,13:15),t_U(:),'linear') - omega_cmd;
        Speed_RMSE_rad_s = sqrt(mean(speed_error.^2,1)).';
        Speed_max_error_rad_s = max(abs(speed_error),[],1).';
    end
    metrics.actuators = table(rotor_names,Min_speed_rad_s,Max_speed_rad_s, ...
        Min_throttle_pct,Max_throttle_pct,At_min_pct_time,At_max_pct_time, ...
        Speed_RMSE_rad_s,Speed_max_error_rad_s,'VariableNames', ...
        {'Rotor','Min_speed_rad_s','Max_speed_rad_s','Min_throttle_pct', ...
        'Max_throttle_pct','At_min_pct_time','At_max_pct_time', ...
        'Speed_RMSE_rad_s','Speed_max_error_rad_s'});
    metrics.servo = struct('min_angle_deg',rad2deg(min(X(:,16))), ...
        'max_angle_deg',rad2deg(max(X(:,16))), ...
        'min_command_deg',rad2deg(min(U(:,4))), ...
        'max_command_deg',rad2deg(max(U(:,4))), ...
        'max_abs_desired_angle_deg',rad2deg(max(abs(params.K_servo_val*U(:,4)))));
    tilt_error = rad2deg(interp1(t,X(:,16),t_U(:),'linear') - params.K_servo_val*U(:,4));
    metrics.servo.RMSE_deg = sqrt(mean(tilt_error.^2));
    metrics.servo.max_abs_error_deg = max(abs(tilt_error));
    metrics.max_throttle_rate_pct_s = nan(3,1);
    if size(U,1) > 1 && ~isempty(omega_cmd)
        metrics.max_throttle_rate_pct_s = max(abs(diff(U(:,1:3),1,1))/controller_step,[],1).';
    end
end

function result = errorMetrics(Quantity, Unit, t, e)
    valid = isfinite(e);
    RMSE = sqrt(mean(e(valid).^2));
    after_5 = valid & t >= 5;
    RMSE_after_5s = sqrt(mean(e(after_5).^2));
    Max_abs_error = NaN;
    if any(valid)
        Max_abs_error = max(abs(e(valid)));
    end
    % Final-window statistics, not a steady-state claim for moving references
    last_5 = valid & t >= t(end)-5;
    Mean_error_last_5s = mean(e(last_5));
    RMSE_last_5s = sqrt(mean(e(last_5).^2));
    result = table(Quantity,Unit,RMSE,RMSE_after_5s,Max_abs_error, ...
        Mean_error_last_5s,RMSE_last_5s);
end

function ts = settlingTime(t,in_band,min_duration)
    ts = NaN;
    last_out = find(~in_band,1,'last');
    if isempty(last_out)
        k = 1;
    else
        k = last_out + 1;
    end
    if k <= length(t) && t(end)-t(k) >= min_duration
        ts = t(k)-t(1);
    end
end

function plotResults(t, X, t_U, U, omega_cmd, ref, params, folder, name, save_figures, ...
    spatial_plot, spatial_margin, spatial_relative_margin)
    has_ref = ~isempty(ref.t);
    position_mode = has_ref && any(ref.position_mode);
    attitude_mode = has_ref && any(ref.attitude_mode);

    % Spatial trajectory
    if ~any(spatial_plot == ["auto", "on", "off"])
        error('Invalid spatial_plot setting.');
    end
    if ~isscalar(spatial_margin) || ~isfinite(spatial_margin) || spatial_margin < 0 || ...
            ~isscalar(spatial_relative_margin) || ~isfinite(spatial_relative_margin) || spatial_relative_margin < 0
        error('Spatial margins must be finite nonnegative scalars.');
    end
    show_spatial = spatial_plot == "on" || ...
        (spatial_plot == "auto" && (position_mode || ~has_ref));
    if show_spatial
        limits = spatialLimits(X,ref,params.L_arm_val,spatial_margin,spatial_relative_margin);
        fig = spatialTrajectory(X,ref,params.L_arm_val,limits,name);
        exportResult(fig,folder,name,'Trajectory',save_figures);
    end

    % Position / altitude responses
    if has_ref && ~position_mode
        fig = resultFigure(name,'Altitude tracking',[16 7]);
        ax = axes(fig);
        responsePlot(ax,t,X(:,3),ref.t,ref.position(:,3),ref.altitude_tracked,'z [m]');
        minimumYSpan(ax,0.02);
        title(ax,fig.Name,'Interpreter','none');
        position_suffix = 'Altitude';
    else
        fig = resultFigure(name,'Position tracking',[16 15]);
        position_suffix = 'Position';
        tl = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
        labels = {'x [m]','y [m]','z [m]'};
        for i = 1:3
            ax = nexttile(tl);
            if has_ref
                mask = ref.position_mode;
                if i == 3, mask = ref.altitude_tracked; end
                responsePlot(ax,t,X(:,i),ref.t,ref.position(:,i),mask,labels{i});
            else
                responsePlot(ax,t,X(:,i),[],[],[],labels{i});
            end
            minimumYSpan(ax,0.02);
            xlabel(ax,'');
        end
        xlabel(tl,'Time [s]');
        title(tl,fig.Name,'Interpreter','none');
    end
    exportResult(fig,folder,name,position_suffix,save_figures);

    % Attitude: only yaw has an independently specified reference in position mode
    fig = resultFigure(name,'Attitude tracking',[16 15]);
    tl = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
    labels = {'\phi [deg]','\theta [deg]','\psi [deg]'};
    for i = 1:3
        ax = nexttile(tl);
        if has_ref
            mask = ref.attitude_mode;
            if i == 3, mask = true(size(ref.t)); end
            actual = unwrap(X(:,3+i));
            desired = unwrap(ref.angles(:,i));
            actual = actual + 2*pi*round((desired(1)-actual(1))/(2*pi));
            responsePlot(ax,t,rad2deg(actual),ref.t,rad2deg(desired),mask,labels{i});
            if i <= 2 && ~isempty(ref.hover_equilibrium_angles)
                yline(ax,rad2deg(ref.hover_equilibrium_angles(i)),'k--', ...
                    'DisplayName','Hover equilibrium');
                legend(ax,'Location','best');
            end
        else
            responsePlot(ax,t,rad2deg(X(:,3+i)),[],[],[],labels{i});
        end
        minimumYSpan(ax,0.2);
        xlabel(ax,'');
    end
    xlabel(tl,'Time [s]');
    title(tl,fig.Name,'Interpreter','none');
    exportResult(fig,folder,name,'Attitude',save_figures);

    if has_ref
        % Tracking errors in controlled coordinates only
        fig = resultFigure(name,'Tracking errors',[16 13]);
        tl = tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
        ax = nexttile(tl); hold(ax,'on');
        if position_mode
            plot(ax,ref.t,ref.pos_error(:,1:3),'LineWidth',1.2);
            legend(ax,'e_x','e_y','e_z','Location','best');
        else
            plot(ax,ref.t,ref.pos_error(:,3),'LineWidth',1.2);
            legend(ax,'e_z','Location','best');
        end
        ylabel(ax,'Position error [m]'); grid(ax,'on');
        minimumYSpan(ax,0.02);
        ax = nexttile(tl); hold(ax,'on');
        if attitude_mode
            plot(ax,ref.t,ref.angle_error_deg,'LineWidth',1.2);
            legend(ax,'e_\phi','e_\theta','e_\psi','Location','best');
        else
            plot(ax,ref.t,ref.angle_error_deg(:,3),'LineWidth',1.2);
            legend(ax,'e_\psi','Location','best');
        end
        ylabel(ax,'Reference angle error [deg]'); grid(ax,'on');
        minimumYSpan(ax,0.2);
        xlabel(tl,'Time [s]');
        title(tl,fig.Name,'Interpreter','none');
        exportResult(fig,folder,name,'Tracking_errors',save_figures);
    end

    % Individual rotor speed references and actual responses
    fig = resultFigure(name,'Rotor speeds',[16 15]);
    tl = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
    for i = 1:3
        ax = nexttile(tl);
        if ~isempty(omega_cmd)
            hold(ax,'on');
            stairs(ax,[t_U(:);t(end)],[omega_cmd(:,i);omega_cmd(end,i)],'k--','LineWidth',1.1,'DisplayName','Reference');
            plot(ax,t,X(:,12+i),'LineWidth',1.3,'DisplayName','Actual');
            legend(ax,'Location','best');
        else
            plot(ax,t,X(:,12+i),'LineWidth',1.3);
        end
        grid(ax,'on'); ylabel(ax,sprintf('\\omega_%d [rad/s]',i));
        minimumYSpan(ax,2);
    end
    xlabel(tl,'Time [s]');
    title(tl,fig.Name,'Interpreter','none');
    exportResult(fig,folder,name,'Rotor_speeds',save_figures);

    % Actuator commands and servo response
    fig = resultFigure(name,'Actuator control',[16 14]);
    tl = tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
    ax = nexttile(tl); hold(ax,'on');
    stairs(ax,[t_U(:);t(end)],[U(:,1:3);U(end,1:3)],'LineWidth',1.2);
    yline(ax,params.u_rotor_max_val,'k:','HandleVisibility','off');
    yline(ax,params.u_rotor_min_val,'k:','HandleVisibility','off');
    grid(ax,'on'); ylabel(ax,'Throttle [%]');
    legend(ax,'u_1','u_2','u_3','Location','best');
    ylim(ax,[params.u_rotor_min_val-2,params.u_rotor_max_val+2]);
    ax = nexttile(tl); hold(ax,'on');
    stairs(ax,[t_U(:);t(end)],rad2deg(params.K_servo_val*[U(:,4);U(end,4)]),'k--','LineWidth',1.1,'DisplayName','Desired tilt');
    plot(ax,t,rad2deg(X(:,16)),'LineWidth',1.3,'DisplayName','Actual tilt');
    grid(ax,'on'); ylabel(ax,'\gamma [deg]');
    minimumYSpan(ax,0.2);
    legend(ax,'Location','best'); xlabel(tl,'Time [s]');
    title(tl,fig.Name,'Interpreter','none');
    exportResult(fig,folder,name,'Actuators',save_figures);
end

function responsePlot(ax,t,actual,t_ref,desired,mask,y_label)
    hold(ax,'on');
    if ~isempty(t_ref) && any(mask)
        desired(~mask) = NaN;
        plot(ax,t_ref,desired,'k--','LineWidth',1.2,'DisplayName','Reference');
    end
    plot(ax,t,actual,'LineWidth',1.3,'DisplayName','Actual');
    grid(ax,'on'); ylabel(ax,y_label); xlabel(ax,'Time [s]');
    xlim(ax,[t(1),t(end)]);
    legend(ax,'Location','best');
end

function fig = resultFigure(trajectory_name,description,dimensions)
    name = [strrep(trajectory_name,'_',' ') ' - ' description];
    fig = figure('Name',name,'NumberTitle','off','Color','w','Units','centimeters', ...
        'Position',[2 2 dimensions],'DefaultAxesFontName','Times New Roman', ...
        'DefaultAxesFontSize',11,'DefaultTextFontName','Times New Roman', ...
        'DefaultTextFontSize',11,'DefaultLineLineWidth',1.2);
end

function exportResult(fig,folder,name,suffix,save_figures)
    formatResultAxes(fig);
    if save_figures
        path = fullfile(folder,[name '_' suffix]);
        savefig(fig,[path '.fig']);
        exportgraphics(fig,[path '.png'],'Resolution',300);
        exportgraphics(fig,[path '.pdf'],'ContentType','vector');
    end
end

function T = roundedMetrics(T,digits)
    for i = 1:width(T)
        if isnumeric(T{:,i})
            T{:,i} = round(T{:,i},digits,'significant');
        end
    end
end

function minimumYSpan(ax,min_span)
    limits = ylim(ax);
    if diff(limits) < min_span
        center = mean(limits);
        ylim(ax,center + [-0.5 0.5]*min_span);
    end
end

function formatResultAxes(fig)
    drawnow;
    axs = findall(fig,'Type','axes');
    for i = 1:numel(axs)
        ax = axs(i);
        ax.XAxis.Exponent = 0;
        ax.YAxis.Exponent = 0;
        xtickformat(ax,tickFormat(ax.XTick));
        ytickformat(ax,tickFormat(ax.YTick));
        if numel(ax.View) == 2 && ax.View(2) ~= 90
            ax.ZAxis.Exponent = 0;
            ztickformat(ax,tickFormat(ax.ZTick));
        end
    end
end

function fmt = tickFormat(ticks)
    ticks = ticks(isfinite(ticks));
    digits = 0;
    while digits < 3 && any(abs(ticks-round(ticks,digits)) > 1e-8)
        digits = digits + 1;
    end
    fmt = sprintf('%%.%df',digits);
end

function limits = spatialLimits(X,ref,L,margin,relative_margin)
    xyz = X(:,1:3);
    if ~isempty(ref.t)
        xyz = [xyz; ref.position(ref.position_mode,:)];
    end
    mins = min(xyz,[],1);
    maxs = max(xyz,[],1);
    % Allow space for the actual-size arms and the rear rotor tilt indicator.
    padding = max(max(margin,L+0.5+0.1),relative_margin*(maxs-mins));
    limits = [mins-padding; maxs+padding];
end

function fig = spatialTrajectory(X,ref,L,limits,name)
    fig = resultFigure(name,'Spatial trajectory',[18 14]);
    ax = axes(fig);
    grid(ax,'on');
    hold(ax,'on');
    axis(ax,'equal');
    xlabel(ax,'x [m]'); ylabel(ax,'y [m]'); zlabel(ax,'z [m]');
    view(ax,45,30);
    xlim(ax,limits(:,1).'); ylim(ax,limits(:,2).'); zlim(ax,limits(:,3).');
    box(ax,'on');

    % World-frame horizontal axes (as in the original animation)
    plot3(ax,limits(:,1).',[0 0],[0 0],':','Color',[0.55 0.55 0.55],'HandleVisibility','off');
    plot3(ax,[0 0],limits(:,2).',[0 0],':','Color',[0.55 0.55 0.55],'HandleVisibility','off');
    colors = ax.ColorOrder;
    colors = colors(mod(0:6,size(colors,1))+1,:);

    % Full trajectory and final aircraft pose
    xyz = X(:,1:3);
    h = gobjects(0,1);
    if ~isempty(ref.t) && any(ref.position_mode)
        pos_ref = ref.position;
        pos_ref(~ref.position_mode,:) = NaN;
        valid = all(isfinite(pos_ref),2);
        if any(valid)
            h(end+1) = plot3(ax,pos_ref(:,1),pos_ref(:,2),pos_ref(:,3),'k--', ...
                'LineWidth',1.2,'DisplayName','Reference');
            if max(max(pos_ref(valid,:),[],1)-min(pos_ref(valid,:),[],1)) < 1e-8
                set(h(end),'Marker','x','MarkerSize',8,'MarkerIndices',find(valid,1));
            end
        end
    end
    h(end+1) = plot3(ax,xyz(:,1),xyz(:,2),xyz(:,3),'Color',colors(2,:), ...
        'LineWidth',1.3,'DisplayName','Actual');
    drawTricopterPose(ax,X(end,:),L,colors);
    legend(ax,h,'Location','best');
    title(ax,fig.Name,'Interpreter','none');
end

function drawTricopterPose(ax,X,L,colors)
    % Arm projections
    r1_B = [ L/2;  sqrt(3)*L/2; 0 ];
    r2_B = [ L/2; -sqrt(3)*L/2; 0 ];
    r3_B = [-L;    0;             0 ];

    Rx = @(phi) [1 0 0;
        0 cos(phi) -sin(phi);
        0 sin(phi) cos(phi)];
    Ry = @(theta) [cos(theta) 0 sin(theta);
        0 1 0;
        -sin(theta) 0 cos(theta)];
    Rz = @(psi) [cos(psi) -sin(psi) 0;
        sin(psi)  cos(psi) 0;
        0 0 1];
    R_BF2WF = @(phi, theta, psi) Rz(psi)*Ry(theta)*Rx(phi);

    pos = X(1:3).';
    R = R_BF2WF(X(4),X(5),X(6));
    gamma = X(16);
    r1 = pos + R*r1_B;
    r2 = pos + R*r2_B;
    r3 = pos + R*r3_B;
    rotors = [r1 r2 r3];
    tail_projection = [0; -sin(gamma); cos(gamma)];
    tail_end = r3 + 0.5*R*tail_projection;

    for i = 1:3
        plot3(ax,[pos(1) rotors(1,i)],[pos(2) rotors(2,i)],[pos(3) rotors(3,i)], ...
            'Color',colors(i+2,:),'LineWidth',3,'HandleVisibility','off');
    end
    plot3(ax,pos(1),pos(2),pos(3),'ko','MarkerSize',8,'MarkerFaceColor','k','HandleVisibility','off');
    plot3(ax,rotors(1,:),rotors(2,:),rotors(3,:),'o','Color',colors(7,:), ...
        'LineStyle','none','MarkerSize',7,'LineWidth',1.5,'HandleVisibility','off');
    plot3(ax,[r3(1) tail_end(1)],[r3(2) tail_end(2)],[r3(3) tail_end(3)], ...
        'Color',colors(1,:),'LineWidth',2,'HandleVisibility','off');
end

function [t_sol, X_sol, t_U, U_sol, omega_cmd_sol] = tricopterClosedLoop( ...
    model, tEnd, X0, t_stamp, targets_t, control_mode_t, PID_params, params, ...
    controller_step, rotor_feedback_step, odeOptions)

    % Fixed controller execution times; ode45 integrates between updates
    if ~isfinite(controller_step) || controller_step <= 0 || ...
            ~isfinite(rotor_feedback_step) || rotor_feedback_step <= 0 || ...
            ~isfinite(tEnd) || tEnd <= 0
        error('Simulation duration and execution periods must be positive and finite.');
    end

    feedback_ratio = rotor_feedback_step/controller_step;
    feedback_interval = round(feedback_ratio);
    if feedback_interval < 1 || abs(feedback_ratio - feedback_interval) > 1e-9
        error('Rotor feedback period must be an integer multiple of the controller period.');
    end

    t_sol = (0:controller_step:tEnd).';
    if tEnd - t_sol(end) > 10*eps(tEnd)
        t_sol(end+1,1) = tEnd;
    else
        t_sol(end) = tEnd;
    end

    t_U = t_sol(1:end-1);
    X_sol = zeros(length(t_sol), length(X0));
    U_sol = zeros(length(t_U), 4);
    omega_cmd_sol = zeros(length(t_U), 3);
    X_sol(1,:) = X0(:).';

    % Controller memory is initialized by tricopter_controller on its first call
    controller_state = [];

    for k = 1:length(t_U)
        tt = t_U(k);
        X = X_sol(k,:).';

        % Ideal sampled speed feedback; [] means no new measurement
        if mod(k-1, feedback_interval) == 0
            omega_feedback = X(13:15);
        else
            omega_feedback = [];
        end

        [~, ind] = min(abs(tt - t_stamp));
        targets = targets_t(:,ind);
        control_mode = control_mode_t(:,ind);

        % Evaluate the controller once, independently of ode45 evaluations
        [U, controller_state, omega_cmd] = tricopter_controller(tt, X, ...
            PID_params, targets, control_mode, params, controller_state, controller_step, omega_feedback);

        U_sol(k,:) = U.';
        omega_cmd_sol(k,:) = omega_cmd.';

        % Zero-order hold: U remains constant over this integration interval
        [t_interval, X_interval] = ode45(@(t, X) double(model(t, X, U)), ...
            [tt t_sol(k+1)], X, odeOptions);

        if abs(t_interval(end) - t_sol(k+1)) > 10*eps(t_sol(k+1)) || ...
                any(~isfinite(X_interval(end,:)))
            error('Model integration failed at t = %.6f s.', tt);
        end
        X_sol(k+1,:) = X_interval(end,:);
    end
end

function targets = getTrajectoryTargetsFormulas(p,angles)
    syms t real
    v = diff(p,t);
    a = diff(v,t);
    w = diff(angles,t);
    eps = diff(w,t);
    targets = [p;v;a;angles;w;eps];
end

function [tt, targets_t, control_mode_t] = circle(tt, omega, radius, z0, yaw0)
    if nargin < 2
        omega = 1;
        radius = 1;
        z0 = 1;
        yaw0 = 0;
    end

    syms t real

    x = radius*sin(omega*t);
    y = -radius*cos(omega*t)+1;
    z = z0;
    roll = 0;
    pitch = 0;
    yaw = yaw0 + omega*t;

    p = [x;y;z];
    angles = [roll;pitch;yaw];

    targets = getTrajectoryTargetsFormulas(p,angles);
    targets_t = double(subs(targets, t, tt));
    control_mode_t = zeros(1,size(tt,2));
end


function [tt, targets_t, control_mode_t] = hover(tt, z0, yaw0)
    if nargin < 2
        z0 = 1;
        yaw0 = 0;
    end

    syms t real

    x = 0;
    y = 0;
    z = z0;
    roll = 0;
    pitch = 0;
    yaw = yaw0;

    p = [x;y;z];
    angles = [roll;pitch;yaw];

    targets = getTrajectoryTargetsFormulas(p,angles);
    targets_t = double(subs(targets, t, tt));
    control_mode_t = zeros(1,size(tt,2));
end

function [tt, targets_t, control_mode_t] = eight(tt, omega, radius, vertical_diff, z0, yaw0)
    if nargin < 2
        omega = 0.5;
        radius = 2;
        vertical_diff = 1;
        z0 = 1;
        yaw0 = 0;
    end

    syms t real

    x = radius*sin(omega*t);
    y = 0.5*radius*sin(2*omega*t);
    z = z0 + vertical_diff/2*sin(omega*t);
    dx = diff(x,t);
    dy = diff(y,t);
    roll = 0;
    pitch = 0;
    yaw = yaw0 + atan2(dy,dx);
    p = [x;y;z];
    angles = [roll;pitch;yaw];

    targets = getTrajectoryTargetsFormulas(p,angles);
    targets_t = double(subs(targets, t, tt));
    control_mode_t = zeros(1,size(tt,2));
end

function [tt, targets_t, control_mode_t] = spiral(tt, omega, radius, r_rate, z0, yaw0)
    if nargin < 2
        omega = 1;
        radius = 2;
        r_rate = 0.1;
        z0 = 1;
        yaw0 = 0;
    end

    syms t real

    r = radius + r_rate*t;
    x = r*sin(omega*t);
    y = -r*cos(omega*t)+1;
    z = z0;

    dx = diff(x,t);
    dy = diff(y,t);

    roll = 0;
    pitch = 0;
    yaw = yaw0 + omega*t;

    p = [x;y;z];
    angles = [roll;pitch;yaw];

    targets = getTrajectoryTargetsFormulas(p,angles);
    targets_t = double(subs(targets, t, tt));
    control_mode_t = zeros(1,size(tt,2));
end

function [tt, targets_t, control_mode_t] = attitude(tt, params, z0, yaw0)
    if nargin < 3
        z0 = 1;
        yaw0 = 0;
    end

    syms t real

    x = 0;
    y = 0;
    z = z0;
    roll = params.eq_roll + deg2rad(10)*(1-cos(0.5*t))/2;
    pitch = deg2rad(10)*(1-cos(0.4*t))/2;
    yaw = yaw0 + deg2rad(30)*(1-cos(0.3*t))/2;

    p = [x;y;z];
    angles = [roll;pitch;yaw];

    targets = getTrajectoryTargetsFormulas(p,angles);
    targets_t = double(subs(targets, t, tt));
    control_mode_t = ones(1,size(tt,2));
end

function [tt, targets_t, control_mode_t] = barrel(tt, params, z0, yaw0, t_start, t_man)
    if nargin < 3
        z0 = 1;
        yaw0 = 0;
        t_start = 0.5;
        t_man = 0.5;
    end

    tt_pos_mode_1 = tt(tt < t_start);
    tt_att_mode = tt(tt >= t_start & tt < t_start + t_man);
    tt_pos_mode_2 = tt(tt >= t_start + t_man);

    syms t real

    x = 0;
    y = 0;
    z = z0;

    roll_pos_mode = 0;
    pitch_pos_mode = 0;
    yaw_pos_mode = yaw0;

    s = (t - t_start)/t_man;

    roll_att_mode = params.eq_roll + 2*pi*(3*s^2 - 2*s^3);

    pitch_att_mode = 0;
    yaw_att_mode = yaw0;

    p = [x;y;z];
    angles_pos_mode = [roll_pos_mode;pitch_pos_mode;yaw_pos_mode];
    angles_att_mode = [roll_att_mode;pitch_att_mode;yaw_att_mode];

    targets_pos_mode = getTrajectoryTargetsFormulas(p,angles_pos_mode);
    targets_att_mode = getTrajectoryTargetsFormulas(p,angles_att_mode);
    targets_t_pos_mode_1 = double(subs(targets_pos_mode, t, tt_pos_mode_1));
    targets_t_att_mode = double(subs(targets_att_mode, t, tt_att_mode));
    targets_t_pos_mode_2 = double(subs(targets_pos_mode, t, tt_pos_mode_2));

    targets_t = [targets_t_pos_mode_1, targets_t_att_mode, targets_t_pos_mode_2];

    control_mode_t_pos_mode_1 = zeros(1,size(tt_pos_mode_1,2));
    control_mode_t_att_mode = ones(1,size(tt_att_mode,2));
    control_mode_t_pos_mode_2 = zeros(1,size(tt_pos_mode_2,2));

    control_mode_t = [control_mode_t_pos_mode_1, control_mode_t_att_mode, control_mode_t_pos_mode_2];
end
