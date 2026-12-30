%% Description
% This file contains tricopter controller implementation consistent with
% STM32 implementation, supporting position and attitude tracking. Includes
% geometric attitude control with model-based compensation, iterative
% control allocation, rotor speed PI control with feedforward, actuator
% constraints and experimental thrust scaling.
%% Functions
function [U, controller_state, omega_cmd] = tricopter_controller(tt,X,PID_params,targets,control_mode,params,controller_state,dt,omega_feedback)

    if isempty(controller_state)
        controller_state.speed_integrator = zeros(3,1);
        % For an initial hover equilibrium, assume the rotors are already running
        controller_state.previous_percent = [rotor_control_from_u_sim(X(13), params);
                                             rotor_control_from_u_sim(X(14), params);
                                             rotor_control_from_u_sim(X(15), params)];
        controller_state.omega_feedback = X(13:15);
        controller_state.feedback_time = -inf;
        controller_state.last_feedback_time = -inf;
    end

    % Update the measurement when a new sample is available
    if ~isempty(omega_feedback)
        controller_state.omega_feedback = omega_feedback(:);
        controller_state.feedback_time = tt;
    end

    m_val = params.m_val;
    g_val = params.g_val;
    Ixx_val = params.Ixx_val;
    Iyy_val = params.Iyy_val;
    Izz_val = params.Izz_val;
    I = diag([Ixx_val, Iyy_val, Izz_val]);
    P_pos = PID_params(1:3);
    D_pos = PID_params(4:6);
    P_att = PID_params(7:9);
    D_att = PID_params(10:12);

    pos = X(1:3);
    phi = X(4);
    theta = X(5);
    psi = X(6);
    vel = X(7:9);
    angle_rates = X(10:12);

    p_t = targets(1:3);
    v_t = targets(4:6);
    a_t = targets(7:9);
    angles_t = targets(10:12);
    w_t = targets(13:15);
    eps_t = targets(16:18);
    
    % Error
    e_p = p_t - pos;
    e_v = v_t - vel;
    a_cmd = a_t + P_pos.*e_p + D_pos.*e_v;
    
    % Thrust vector
    F_des = m_val*(a_cmd + g_val*[0;0;1]);

    % Rotation matrix BF -> WF
    R_ = @(phi, theta, psi) [cos(psi)*cos(theta) ...
        cos(psi)*sin(theta)*sin(phi) - sin(psi)*cos(phi) ...
        cos(psi)*sin(theta)*cos(phi) + sin(psi)*sin(phi);
        sin(psi)*cos(theta) ...
        sin(psi)*sin(theta)*sin(phi) + cos(psi)*cos(phi)...
        sin(psi)*sin(theta)*cos(phi) - cos(psi)*sin(phi);
        -sin(theta) ...
        cos(theta)*sin(phi)...
        cos(theta)*cos(phi)];
    R = R_(phi, theta, psi);

    % Transformation of euler angle rates to body angular speeds
    Euler2B = @ (phi, theta) [1, 0, -sin(theta);
        0, cos(phi), sin(phi)*cos(theta);
        0, -sin(phi), cos(phi)*cos(theta)];
    w = Euler2B(phi,theta)*angle_rates;

    switch control_mode
        case 0

            F_cmd = norm(F_des);

            % Construction of rotation matrix of desired position
            if F_cmd > 1e-9
                bz = F_des/F_cmd;
            else
                bz = [0;0;1];
            end
            byaw = [cos(angles_t(3));sin(angles_t(3));0];
            by = cross(bz,byaw);
            if norm(by) < 1e-9
                % Alternative heading vector for a degenerate thrust direction
                byaw = [-sin(angles_t(3));cos(angles_t(3));0];
                by = cross(bz,byaw);
            end
            by = by/norm(by);
            bx = cross(by,bz);
            R_force = [bx,by,bz];

            phi_eq = params.eq_roll;

            R_trim = [1 0 0;
                0 cos(phi_eq) -sin(phi_eq);
                0 sin(phi_eq)  cos(phi_eq)];

            Rd = R_force*R_trim;

            psi_d = atan2(Rd(2,1), Rd(1,1));
            w_d_b = zeros(3,1);
            eps_d_b = zeros(3,1);

        case 1

            Euler2B_dot = @ (phi, theta, phi_dot, theta_dot) [0, 0, -cos(theta)*theta_dot;
                0, -sin(phi)*phi_dot, cos(phi)*phi_dot*cos(theta)-sin(phi)*sin(theta)*theta_dot;
                0, -cos(phi)*phi_dot, -sin(phi)*phi_dot*cos(theta)-cos(phi)*sin(theta)*theta_dot];

            Rd = R_(angles_t(1), angles_t(2), angles_t(3));

            E = Euler2B(angles_t(1), angles_t(2));
            
            E_dot = Euler2B_dot(angles_t(1), angles_t(2), w_t(1), w_t(2));

            psi_d = angles_t(3);
            w_d_b = R.'*Rd*(E*w_t);
            eps_d_b = R.'*Rd*(E*eps_t + E_dot*w_t);
    end

    % From Control of Complex Maneuvers for a Quadrotor UAV using Geometric Methods on SE(3)
    % Method of calculating angle errors
    SO = (Rd.'*R - R.'*Rd)/2;
    e_R = [SO(3,2);SO(1,3);SO(2,1)];
    if params.use_wrapped_yaw
        e_R(3) = wrap_pi(psi - psi_d);
    end

    % Body angular speeds error
    e_w = w - w_d_b;

    % Desired moments
    M_cmd = -P_att.*e_R -D_att.*e_w + cross(w, I*w) - I*(cross(w,w_d_b) - eps_d_b);
    M_cmd = limitMoments(M_cmd, params);

    switch control_mode
        case 0

            % Body-Z component of the desired force for the trimmed orientation
            F_cmd = F_cmd*cos(phi_eq);

            % Calculating control signals from desired thrust vector and moments
            F_cmd = min(max(F_cmd, 0), 3*params.F_max);
            [F_rotors, alfa_s_cmd] = tricopterMixer(F_cmd,M_cmd,params);

        case 1

            % Gravity/altitude compensation with rear rotor lateral thrust
            [F_rotors, alfa_s_cmd, valid] = attitudeModeThrustAltitude(F_des, R, M_cmd, params);
            if ~valid
                % Inactive controller: bypass PI and slew limit, as in the STM32
                U = zeros(4,1);
                omega_cmd = zeros(3,1);
                return;
            end
    end

    [U, controller_state, omega_cmd] = actuatorCommands(F_rotors, alfa_s_cmd, params, controller_state, dt);
end

function M_cmd = limitMoments(M_cmd, params)
    if params.use_moment_limits
        M_cmd = min(max(M_cmd, -params.M_max), params.M_max);
    end
end

function angle = wrap_pi(angle)
    % Same boundary convention as the STM32 implementation
    while angle > pi
        angle = angle - 2*pi;
    end
    while angle < -pi
        angle = angle + 2*pi;
    end
end

function [F_rotors, alfa_s_cmd] = tricopterMixer(F_cmd, M_cmd, params)
    % Iterative static allocation used in the STM32 controller
    % Gyroscopic and servo reaction moments not included
    L_arm_val = params.L_arm_val;
    kappa = params.k_m_val/params.k_f_val;
    s1_val = params.s1_val;
    s2_val = params.s2_val;
    s3_val = params.s3_val;

    % Initial estimate of rear rotor thrust
    front_force_difference = 2*M_cmd(1)/(sqrt(3)*L_arm_val);
    F3_est = max(F_cmd/3, 0.05*params.m_val*params.g_val);
    alfa_s_cmd = 0;
    F3 = F3_est;

    for iteration = 1:3
        % Reaction torque generated by the front rotors
        front_force_sum = F_cmd - F3_est*cos(alfa_s_cmd);
        front_yaw_drag = 0.5*kappa*((s1_val+s2_val)*front_force_sum + ...
            (s1_val-s2_val)*front_force_difference);
        tail_yaw_required = M_cmd(3) - front_yaw_drag;

        % From identity A*sin(alfa) + B*cos(alfa) = C*sin(alfa+beta)
        A = F3_est*L_arm_val;
        B = F3_est*s3_val*kappa;
        yaw_authority = sqrt(A^2 + B^2);

        if yaw_authority > 1e-6
            asin_arg = min(max(tail_yaw_required/yaw_authority, -1), 1);
            alfa_s_cmd = asin(asin_arg) - atan2(B,A);
        else
            alfa_s_cmd = -atan2(s3_val*kappa, L_arm_val);
        end

        % Physical servo angle limitation
        alfa_s_cmd = min(max(alfa_s_cmd, -params.gamma_max_val), params.gamma_max_val);

        % Rear rotor thrust from the pitch moment equation
        denominator = 3/2*L_arm_val*cos(alfa_s_cmd) - s3_val*kappa*sin(alfa_s_cmd);
        if abs(denominator) < 1e-6
            F_rotors = zeros(3,1);
            alfa_s_cmd = 0;
            return;
        end

        F3 = (M_cmd(2)+0.5*L_arm_val*F_cmd)/denominator;
        F3_est = max(F3, 0.001);
    end

    F2 = (F_cmd - F3*cos(alfa_s_cmd) - front_force_difference)/2;
    F1 = F_cmd - F3*cos(alfa_s_cmd) - F2;

    % Rotor thrust limitations
    F_rotors = min(max([F1; F2; F3], 0), params.F_max);
end

function [U, controller_state, omega_cmd] = actuatorCommands(F_rotors, alfa_s_cmd, params, controller_state, dt)
    % Experimental thrust scaling
    F_rotors = params.thrust_scale*F_rotors;
    omega_cmd = sqrt(F_rotors/params.k_f_val);

    % Feedforward from the inverse static rotor characteristic
    u_ff = [rotor_control_from_u_sim(omega_cmd(1), params);
            rotor_control_from_u_sim(omega_cmd(2), params);
            rotor_control_from_u_sim(omega_cmd(3), params)];

    % Rotor speed PI feedback and throttle limitation
    [u_rotors, controller_state] = rotorSpeedController(omega_cmd, u_ff, params, controller_state, dt);

    U = [u_rotors; alfa_s_cmd/params.K_servo_val];
end

function [u_rotors, controller_state] = rotorSpeedController(omega_cmd, u_ff, params, controller_state, dt)
    correction = zeros(3,1);

    if params.use_rotor_PI
        e_w_rotors = omega_cmd - controller_state.omega_feedback;

        % Integrate only when a new rotor speed measurement is available
        if controller_state.feedback_time ~= controller_state.last_feedback_time
            if isfinite(controller_state.last_feedback_time)
                feedback_dt = controller_state.feedback_time - controller_state.last_feedback_time;
            else
                feedback_dt = dt;
            end
            if feedback_dt <= 0 || feedback_dt > 0.10
                feedback_dt = 0.006;  % Same fallback as the STM32
            end

            controller_state.speed_integrator = controller_state.speed_integrator + ...
                params.speed_Ki*e_w_rotors*feedback_dt;
            controller_state.speed_integrator = min(max(controller_state.speed_integrator, ...
                -params.speed_I_max), params.speed_I_max);
            controller_state.last_feedback_time = controller_state.feedback_time;
        end

        % Proportional correction remains active between feedback updates
        correction = params.speed_Kp*e_w_rotors + controller_state.speed_integrator;
    end

    % Throttle saturation
    target_percent = min(max(u_ff + correction, params.u_rotor_min_val), params.u_rotor_max_val);

    % Throttle rate limitation
    if params.use_throttle_slew
        max_step = params.throttle_slew_rate*dt;
        delta = min(max(target_percent - controller_state.previous_percent, -max_step), max_step);
        u_rotors = controller_state.previous_percent + delta;
    else
        u_rotors = target_percent;
    end

    u_rotors = min(max(u_rotors, params.u_rotor_min_val), params.u_rotor_max_val);
    controller_state.previous_percent = u_rotors;
end

function u = rotor_control_from_u_sim(w, params)

    if w <= 0
        u = params.u_rotor_min_val;
        return;
    elseif w >= params.omega_max
        u = params.u_rotor_max_val;
        return;
    end

    w_target = w / params.K_rotor_val;

    r = roots([params.c_coeff_val, ...
               params.b_coeff_val, ...
               params.a_coeff_val, ...
               -w_target]);

    r = real(r(abs(imag(r)) < 1e-8));

    r = r(r >= params.u_rotor_min_val - 1e-8 & ...
          r <= params.u_rotor_max_val + 1e-8);

    if numel(r) ~= 1
        error('Cannot determine valid throttle for w = %.3f rad/s', w);
    end

    u = min(max(r(1), params.u_rotor_min_val), params.u_rotor_max_val);
end

function [F_rotors, alfa_s_cmd, valid] = attitudeModeThrustAltitude(F_des, R, M_cmd, params)

    valid = true;

    % Desired world-frame vertical force
    if params.use_altitude_feedback
        F_vertical_cmd = max(0, F_des(3));
    else
        F_vertical_cmd = params.m_val*params.g_val;
    end

    vertical_projection = R(3,3);

    % Experimental guard
    if vertical_projection <= 1e-6 || ...
            (params.use_attitude_safety_limits && vertical_projection < params.min_vertical_projection)
        F_rotors = zeros(3,1);
        alfa_s_cmd = 0;
        valid = false;
        return;
    end

    % Initial collective thrust estimate
    F_cmd = min(max(F_vertical_cmd/vertical_projection, 0), 3*params.F_max);

    % Correct the world-Z force for the lateral component of rear thrust
    for iteration = 1:3
        [F_rotors, alfa_s_cmd] = tricopterMixer(F_cmd, M_cmd, params);
        Fy_B = -F_rotors(3)*sin(alfa_s_cmd);
        Fz_B = F_rotors(1) + F_rotors(2) + F_rotors(3)*cos(alfa_s_cmd);
        predicted_fz = R(3,2)*Fy_B + R(3,3)*Fz_B;

        correction = (F_vertical_cmd - predicted_fz)/vertical_projection;
        F_cmd = min(max(F_cmd + correction, 0), 3*params.F_max);
    end

    % Recalculate actuator targets for the final corrected collective
    [F_rotors, alfa_s_cmd] = tricopterMixer(F_cmd, M_cmd, params);
end
