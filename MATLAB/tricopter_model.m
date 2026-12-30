%% Description
% Tricopter dynamics model derived from Lagrangian, taking into
% consideration non-conservative forces like:
%   - Thrust
%   - Moments created by rotor thrust
%   - Momentes created by rotor drag
%   - Moment created from servo reaction force
%   - Gyroscopic effect of tail rotor caused by servo tilting
%   - Body drag (not identified)
%
% Possible additions:
%   - Rotor dissipation
%% Clearing workspace
clear; clc; close all;
%% Enabling forces
enable_body_air_drag = false;
%% Parameter values
% Mass and gravity
model_params.m_val = 1.959;
model_params.g_val = 9.80665;
% Moments of inertia
model_params.Ixx_val = 0.043270905;
model_params.Iyy_val = 0.057285173;
model_params.Izz_val = 0.099123053;
% Body air drag coeffs
model_params.C_drag_xx_val = 0.025;
model_params.C_drag_yy_val = 0.025;
model_params.C_drag_zz_val = 0.045;
% Construction parameters- arm length, default spin directions of rotors
model_params.L_arm_val = 0.4;
model_params.s1_val = 1;
model_params.s2_val = -1;
model_params.s3_val = 1;
% Rotor parameters- thrust, tourue
model_params.k_f_val = 1.553909e-05;
model_params.k_m_val = 2.981206e-07;
% Rotor and servo parameters- time constants and gain
model_params.K_rotor_val = 1.000176;
model_params.T_rotor_val = 0.048904;
model_params.K_servo_val = 1.010856;
model_params.T_servo_val = 0.120925;
model_params.Z_servo_val = 0.673368;
% Servo parameters- inertia moments (polar and along body x axis)
model_params.Ir_s_val = 2.0e-3; 
model_params.Ir_p_val = 8.0e-5;
% w = f(u) = a*x + b*x^2 + c*x^3 polynominal coeffs (assuming control signal under 50%)
model_params.a_coeff_val = 28.006084056518347;
model_params.b_coeff_val = -0.347944866444300;
model_params.c_coeff_val = 0.003003844716821;
model_params.u_rotor_min_val = 0.0;
model_params.u_rotor_max_val = 50.0;
% Desired physical servo angle limits and corresponding command limits
model_params.gamma_max_val = deg2rad(45);
model_params.u_servo_max_val = model_params.gamma_max_val/model_params.K_servo_val;
model_params.u_servo_min_val = -model_params.u_servo_max_val;
%% Symbolic variables
syms x(t) y(t) z(t) alfa_x(t) alfa_y(t) alfa_z(t) w1(t) w2(t) w3(t) alfa_s(t)
syms m Ixx Iyy Izz g k_f L_arm s1 s2 s3 k_m Ir_s Ir_p K_rotor T_rotor K_servo T_servo Z_servo ...
C_drag_xx C_drag_yy C_drag_zz a_coeff b_coeff c_coeff 
% s variables - 1 for clockwise rotation, -1 for counter-clockwise
%% Lagrangian

%%% Frame transformations
% Redundant variables for readability
phi = alfa_x(t);
theta = alfa_y(t);
psi = alfa_z(t);

% Rotational matrices from BF to WF for each axis (Body Frame -> World Frame)
Rx = [1 0 0;
    0 cos(phi) -sin(phi);
    0 sin(phi) cos(phi)];

Ry = [cos(theta) 0 sin(theta);
    0 1 0;
    -sin(theta) 0 cos(theta)];

Rz = [cos(psi) -sin(psi) 0;
    sin(psi)  cos(psi) 0;
    0 0 1];

% Rotational matrix from BF to WF
R_BF2WF = Rz*Ry*Rx;

% Construction of matrix mapping Euler angular rates to body angular rates
roll_axis = [1; 0; 0];

pitch_axis = simplify(Rx.' * [0; 1; 0]);

yaw_axis = simplify(Rx.' * Ry.' * [0; 0; 1]);

Euler2B = simplify([roll_axis, pitch_axis, yaw_axis]);

% Needed for controller
Euler2B_dot_ = diff(Euler2B, t);

angle_rates = [diff(alfa_x(t), t);
    diff(alfa_y(t), t);
    diff(alfa_z(t), t)];

% Body angular velocity expressed with Euler angle rates
w_B = simplify(Euler2B*angle_rates);

%%% Kinetic energy
% Moments of inertia
I = diag([Ixx, Iyy, Izz]);

T_t = 1/2*m*(diff(x, t)^2 + diff(y, t)^2 + diff(z, t)^2);
T_r = simplify(1/2*w_B'*I*w_B);
T = T_t + T_r;

% Potential energy
V = m*g*z;

% Lagrangian
L = simplify(T - V);
%% Non-conservative forces
% Rotor thrust
F1 = k_f*w1*abs(w1);
F2 = k_f*w2*abs(w2);
F3 = k_f*w3*abs(w3);
Q_rotor_thrust_BF = [0; -F3*sin(alfa_s); F1 + F2 + F3*cos(alfa_s)];
Q_rotor_thrust_WF = R_BF2WF * Q_rotor_thrust_BF;

% Body air drag
if enable_body_air_drag==true
    C_drag = diag([C_drag_xx,C_drag_yy,C_drag_zz]);
    v_W = [diff(x,t);diff(y,t);diff(z,t)];
    v_B = R_BF2WF' * v_W;
    Q_body_drag_BF = -C_drag * (v_B.*abs(v_B));
    Q_body_drag_WF = R_BF2WF * Q_body_drag_BF;
else
    Q_body_drag_WF = [0;0;0];
end

% Rotor moments
tau_1 = F1*L_arm;
tau_2 = F2*L_arm;
tau_3 = F3*L_arm;
Q_rotor_moments_BF = [sqrt(3)/2*(tau_1-tau_2); tau_3*cos(alfa_s) - 1/2*(tau_1+tau_2); tau_3*sin(alfa_s)];

% Rotor drag (autorotational effect)
tau_r1 = s1*k_m*w1*abs(w1);
tau_r2 = s2*k_m*w2*abs(w2);
tau_r3 = s3*k_m*w3*abs(w3);
Q_rotor_drag_BF = tau_r1*[0; 0; 1] + tau_r2*[0; 0; 1] + tau_r3*[0; -sin(alfa_s); cos(alfa_s)];

% Servo reaction
Q_servo_BF = [-Ir_s*diff(alfa_s, t, 2); 0; 0];

% Change of rear rotor axis caused by servo motion
n3_dot_servo = diff(alfa_s,t) * ...
    [0; -cos(alfa_s); -sin(alfa_s)];

% Gyroscopic reaction moment acting on the body
Q_gyro_3_servo_BF = s3*Ir_p*w3*n3_dot_servo;

% Collecting all terms
Q_moments_BF = Q_rotor_moments_BF + Q_rotor_drag_BF + Q_servo_BF + Q_gyro_3_servo_BF;

Q_moments_WF = Euler2B' * Q_moments_BF;

Q_forces_WF = Q_rotor_thrust_WF + Q_body_drag_WF;

Q = [Q_forces_WF; Q_moments_WF];
%% Euler-Lagrange equation
q = [x, y, z, alfa_x, alfa_y, alfa_z];
dL_dt_ddq = diff(jacobian(L, diff(q, t)), t).';
dL_dq = jacobian(L, q).';

EL_eq = dL_dt_ddq - dL_dq == Q;
%% RHS
EL_lhs = simplify(dL_dt_ddq - dL_dq);

% EL equation in matrix form: M_q(q)*ddq + h_q(q,dq) = Q 
ddq = [diff(x, t, 2); diff(y, t, 2); diff(z, t, 2); diff(phi, t, 2); diff(theta, t, 2); diff(psi, t, 2)];
M_q = simplify(jacobian(EL_lhs, ddq));
h_q = simplify(EL_lhs - M_q*ddq);

% Calcuation of RHS
EL_rhs = M_q \ (Q - h_q);
%% Substitution of generalized coordinates with state variables
syms x1(t) x2(t) x3(t) x4(t) x5(t) x6(t) x7(t) x8(t) x9(t) x10(t) x11(t) x12(t) x13(t) x14(t) x15(t) x16(t) x17(t) u1(t) u2(t) u3(t) u4(t)

x_sv = [x1(t) x2(t) x3(t) x4(t) x5(t) x6(t) x7(t) x8(t) x9(t) x10(t) x11(t) x12(t) x13(t) x14(t) x15(t) x16(t) x17(t)];

EL2sv = subs(EL_rhs, [x(t) y(t) z(t) alfa_x(t) alfa_y(t) alfa_z(t) w1(t) w2(t) w3(t) alfa_s(t)], ...
    [x1 x2 x3 x4 x5 x6 x13 x14 x15 x16]);
EL2sv = subs(EL2sv, [diff(x1,2) diff(x2,2) diff(x3,2) diff(x4,2) diff(x5,2) diff(x6,2) diff(x16,2)], ...
    [diff(x7) diff(x8) diff(x9) diff(x10) diff(x11) diff(x12) diff(x17)]);
EL2sv = subs(EL2sv, [diff(x1) diff(x2) diff(x3) diff(x4) diff(x5) diff(x6) diff(x16)], [x7 x8 x9 x10 x11 x12 x17]);

servo_dd = (u4(t)*K_servo - x16(t))/T_servo^2 - (2*Z_servo/T_servo)*x17(t);

actuators_sv_eq = sym(zeros(5,1));

w_1_target = a_coeff*u1(t) + b_coeff*u1(t)^2 + c_coeff*u1(t)^3;
w_2_target = a_coeff*u2(t) + b_coeff*u2(t)^2 + c_coeff*u2(t)^3;
w_3_target = a_coeff*u3(t) + b_coeff*u3(t)^2 + c_coeff*u3(t)^3;

actuators_sv_eq(1) = diff(x13(t), t) == (w_1_target*K_rotor - x13(t))/T_rotor;
actuators_sv_eq(2) = diff(x14(t), t) == (w_2_target*K_rotor - x14(t))/T_rotor;
actuators_sv_eq(3) = diff(x15(t), t) == (w_3_target*K_rotor - x15(t))/T_rotor;
actuators_sv_eq(4) = diff(x16(t), t) == x17;
actuators_sv_eq(5) = diff(x17(t), t) == servo_dd;

% Adding servo acceleration to x10
EL2sv = subs(EL2sv, diff(x17(t), t), servo_dd);

dd_ss_eq = [diff(x7(t),  t) == [1 0 0 0 0 0]*EL2sv;
            diff(x8(t),  t) == [0 1 0 0 0 0]*EL2sv;
            diff(x9(t),  t) == [0 0 1 0 0 0]*EL2sv;
            diff(x10(t), t) == [0 0 0 1 0 0]*EL2sv;
            diff(x11(t), t) == [0 0 0 0 1 0]*EL2sv;
            diff(x12(t), t) == [0 0 0 0 0 1]*EL2sv];

sv_eq = [diff(x1(t), t) == x7(t);
         diff(x2(t), t) == x8(t);
         diff(x3(t), t) == x9(t);
         diff(x4(t), t) == x10(t);
         diff(x5(t), t) == x11(t);
         diff(x6(t), t) == x12(t);
         dd_ss_eq;
         actuators_sv_eq];
%% Paramater setting
sv_eq_w_parameters = subs(sv_eq, [m Ixx Iyy Izz g k_f L_arm s1 s2 s3 k_m Ir_s Ir_p K_rotor T_rotor K_servo T_servo Z_servo ...
    C_drag_xx C_drag_yy C_drag_zz, a_coeff, b_coeff, c_coeff], ...
    [model_params.m_val, model_params.Ixx_val, model_params.Iyy_val, model_params.Izz_val, model_params.g_val, ...
    model_params.k_f_val, model_params.L_arm_val, model_params.s1_val, model_params.s2_val, model_params.s3_val, model_params.k_m_val, ...
    model_params.Ir_s_val, model_params.Ir_p_val, model_params.K_rotor_val, model_params.T_rotor_val, ...
    model_params.K_servo_val, model_params.T_servo_val, model_params.Z_servo_val, ...
    model_params.C_drag_xx_val model_params.C_drag_yy_val model_params.C_drag_zz_val, ...
    model_params.a_coeff_val, model_params.b_coeff_val, model_params.c_coeff_val]);
%% Generation of numerical nonlinear model function
rhs_sv_w_parameters = rhs(sv_eq_w_parameters);

syms X [17 1] real
syms U [4 1] real

states = [x1(t); x2(t); x3(t); x4(t); x5(t); x6(t);
             x7(t); x8(t); x9(t); x10(t); x11(t); x12(t);
             x13(t); x14(t); x15(t); x16(t); x17(t)];

inputs = [u1(t); u2(t); u3(t); u4(t)];

tricopter_nl_eq = subs(rhs_sv_w_parameters, [states; inputs], [X; U]);

% Proper substitution check
symvar(tricopter_nl_eq)

% Conversion to matlab function
nl_model = matlabFunction(tricopter_nl_eq, 'Vars', {t, X, U});
%% Solution for hovering equilibrum point (analytical and numerical)

%%% Analytical
alfa_s_ep = -atan(model_params.s3_val*model_params.k_m_val/(model_params.L_arm_val*model_params.k_f_val));
F3_vertical_ep = model_params.m_val*model_params.g_val/sqrt(tan(alfa_s_ep)^2 + (3+2*tan(alfa_s_ep)^2)^2);
F_front_ep = F3_vertical_ep*(1 + tan(alfa_s_ep)^2);
F3_eq = F3_vertical_ep/cos(alfa_s_ep);

w1_ep = sqrt(F_front_ep/model_params.k_f_val);
w2_ep = sqrt(F_front_ep/model_params.k_f_val);
w3_ep = sqrt(F3_eq/model_params.k_f_val);

F_body_y = -F3_eq*sin(alfa_s_ep);
F_body_z = 2*F_front_ep + F3_eq*cos(alfa_s_ep);

phi_ep = atan2(F_body_y, F_body_z);

X_eq_analytic = zeros(17,1);
X_eq_analytic(4) = phi_ep;
X_eq_analytic(13) = w1_ep;
X_eq_analytic(14) = w2_ep;
X_eq_analytic(15) = w3_ep;
X_eq_analytic(16) = alfa_s_ep;

U_eq_analytic = [rotor_control_from_u(w1_ep, model_params);
    rotor_control_from_u(w2_ep, model_params);
    rotor_control_from_u(w3_ep, model_params);
    alfa_s_ep/model_params.K_servo_val];

%%% Numerical
[X_eq_num, U_eq_num] = findTricopter_EP(nl_model, model_params);

%%% Absolute difference
disp("State absoulte error:");
disp(abs(X_eq_analytic - X_eq_num));
disp("Control absoulte error:");
disp(abs(U_eq_analytic - U_eq_num));

%%% Verification of the obtained equilibrium points
X_eq_analytic_residual = double(nl_model(0, X_eq_analytic, U_eq_analytic));
X_eq_num_residual = double(nl_model(0, X_eq_num, U_eq_num));

disp("State derivatives at the analytical equilibrium:");
disp(X_eq_analytic_residual.');
disp("State derivatives at the numerical equilibrium:");
disp(X_eq_num_residual.');

%%% Saving roll
model_params.eq_roll = X_eq_analytic(4);
%% Functions

function [X_eq, U_eq] = findTricopter_EP(model, params)

    w0 = sqrt(params.m_val*params.g_val/(3*params.k_f_val));

    ep0 = [0;
        0;
        0;
        w0;
        w0;
        w0;
        0];
    
    sol = fsolve(@(ep) tricopter_EP(ep, model, params), ep0);

    X_eq = zeros(17,1);
    X_eq(1:3) = [0;0;0];
    X_eq(4:6) = [sol(1);sol(2);sol(3)];
    X_eq(7:9) = [0;0;0];
    X_eq(10:12) = [0;0;0];
    X_eq(13:15) = [sol(4);sol(5);sol(6)];
    X_eq(16) = sol(7);
    X_eq(17) = 0;

    U_eq = [rotor_control_from_u(sol(4), params);
            rotor_control_from_u(sol(5), params);
            rotor_control_from_u(sol(6), params);
            sol(7)/params.K_servo_val];
end

function res = tricopter_EP(EP, model, params)
    X = zeros(17,1);
    X(1:3) = [0;0;0];
    X(4:6) = [EP(1);EP(2);EP(3)];
    X(7:9) = [0;0;0];
    X(10:12) = [0;0;0];
    X(13:15) = [EP(4);EP(5);EP(6)];
    X(16) = EP(7);
    X(17) = 0;

    U = [0;
        0;
        0;
        EP(7)/params.K_servo_val];

    dX = double(model(0, X, U));
    res = [dX(7:12); EP(3)];
end

function u = rotor_control_from_u(w, params)
    % w = K_rotor * (a*u + b*u^2 + c*u^3)
    w_target = w / params.K_rotor_val;

    r = roots([params.c_coeff_val, params.b_coeff_val, params.a_coeff_val, -w_target]);
    r = real(r(abs(imag(r)) < 1e-8));
    r = r(r >= params.u_rotor_min_val & r <= params.u_rotor_max_val);
    if numel(r) ~= 1
        error("Could not determine throttle for w = %.3f rad/s", w);
    end
    u = r(1);
end