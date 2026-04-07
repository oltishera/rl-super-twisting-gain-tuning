%% Overview

% This script compares a baseline Super-Twisting controller (with fixed gains)
% with a DDPG-tuned Super-Twisting sliding mode controller.
%
% The DDPG rollout is generated in Python and imported here.
% The script computes performance metrics and generates comparison plots
% and a table showing the relative improvement in each metric. 

close all;
clear;
clc;

%% Load rollout data generated in Python (DDPG controller)
% If rollout data is already available in .mat format, this section can be skipped.

% --- Reset persistent states inside super_twisting (v and internal states) ---
clear super_twisting

% --- Import rollout data from Python ---
k1_ddpg = load("k1_traj.txt");   k1_ddpg = k1_ddpg(:);
k2_ddpg = load("k2_traj.txt");   k2_ddpg = k2_ddpg(:);
xs_raw  = load("xs.txt");        xs_raw  = xs_raw(:);
s_ddpg  = load("s_traj.txt");    s_ddpg  = s_ddpg(:);
u_ddpg  = load("u_traj.txt");    u_ddpg  = u_ddpg(:);

%% Baseline ST simulation and comparison with DDPG

% Processing of loaded Python data

L = length(xs_raw);
Nddpg = floor(L/2);

x1_ddpg = xs_raw(1:Nddpg);
x2_ddpg = xs_raw(Nddpg+1:2*Nddpg);
xs_ddpg = [x1_ddpg, x2_ddpg];

% Truncate other DDPG vectors to Nddpg

k1_ddpg = k1_ddpg(1:min(end, Nddpg));
k2_ddpg = k2_ddpg(1:min(end, Nddpg));
s_ddpg  = s_ddpg(1:min(end, Nddpg));
u_ddpg  = u_ddpg(1:min(end, Nddpg));

% --- Baseline ST simulation ---
Ts = 0.01;
T  = 20;
steps = round(T/Ts);

x1_init = 0; % Initial condition
x2_init = 2;

x = [x1_init; x2_init];

X_st = zeros(steps, 2);
S_st = zeros(steps, 1);
U_st = zeros(steps, 1);

k1_init_gain = NaN;
k2_init_gain = NaN;

for i = 1:steps
    [x_next, s_val, u_val, k1, k2] = super_twisting(x);

    X_st(i,:) = x';
    S_st(i)   = s_val;
    U_st(i)   = u_val;

    % store the (constant) gains once (they are frozen after first call)

    if i == 1
        k1_init_gain = k1;
        k2_init_gain = k2;
    end

    x = x_next;
end

fprintf('Baseline gains (fixed): k1 = %.2f | k2 = %.2f\n', k1_init_gain, k2_init_gain);

% --- SAME number of samples for both controllers ---

N = min(steps, Nddpg);
t = (0:N-1)' * Ts;

X_st = X_st(1:N,:);
S_st = S_st(1:N);
U_st = U_st(1:N);

xs_ddpg = xs_ddpg(1:N,:);
s_ddpg  = s_ddpg(1:N);
u_ddpg  = u_ddpg(1:N);
k1_ddpg = k1_ddpg(1:N);
k2_ddpg = k2_ddpg(1:N);

% --- Regulation metrics ---

eps_reg = 5e-4;
eps_s   = 5e-4;

% 2-norms
xnorm_st   = vecnorm(X_st,   2, 2);   % Nx1
xnorm_ddpg = vecnorm(xs_ddpg, 2, 2);   % Nx1

% Helper: first index after which norm stays below eps forever
below_st = (xnorm_st <= eps_reg);
all_below_from_i_st = flipud(cumprod(flipud(double(below_st))) > 0);
idx_reg_st = find(all_below_from_i_st, 1, 'first');
t_reg_st = NaN;
if ~isempty(idx_reg_st), t_reg_st = t(idx_reg_st); end

below_ddpg = (xnorm_ddpg <= eps_reg);
all_below_from_i_ddpg = flipud(cumprod(flipud(double(below_ddpg))) > 0);
idx_reg_ddpg = find(all_below_from_i_ddpg, 1, 'first');
t_reg_ddpg = NaN;
if ~isempty(idx_reg_ddpg), t_reg_ddpg = t(idx_reg_ddpg); end

% Regulation metric for s: |s(t)|
snorm_st   = abs(S_st(:));
snorm_ddpg = abs(s_ddpg(:));

below_s_st = (snorm_st <= eps_s);
all_below_from_i_s_st = flipud(cumprod(flipud(double(below_s_st))) > 0);
idx_reg_s_st = find(all_below_from_i_s_st, 1, 'first');
t_reg_s_st = NaN;
if ~isempty(idx_reg_s_st), t_reg_s_st = t(idx_reg_s_st); end

below_s_ddpg = (snorm_ddpg <= eps_s);
all_below_from_i_s_ddpg = flipud(cumprod(flipud(double(below_s_ddpg))) > 0);
idx_reg_s_ddpg = find(all_below_from_i_s_ddpg, 1, 'first');
t_reg_s_ddpg = NaN;
if ~isempty(idx_reg_s_ddpg), t_reg_s_ddpg = t(idx_reg_s_ddpg); end

% --- PLOTS ---

% 1) States evolution

figure;
plot(t, X_st(:,1),'Color', [0.0000, 0.4470, 0.7410], 'LineWidth', 1.6); hold on;
plot(t, X_st(:,2),'Color', [0.8500, 0.3250, 0.0980], 'LineWidth', 1.6);
plot(t, x1_ddpg(1:N),'--', 'Color', [0.0000, 0.4470, 0.7410], 'LineWidth', 1.6);
plot(t, x2_ddpg(1:N),'--', 'Color', [0.8500, 0.3250, 0.0980], 'LineWidth', 1.6);
grid on; axis square;
xlim([0 8])
legend('ST: x_1','ST: x_2','ST+DDPG: x_1','ST+DDPG: x_2','Location','northeast');
title('State Response', 'FontSize', 16);
xlabel('Time [s]', FontSize=14, FontWeight='bold' ); 
ylabel('States', FontSize=14, FontWeight='bold' );

% 1b) State regulation 

figure;
plot(t, xnorm_st, 'LineWidth', 1.6); hold on;
plot(t, xnorm_ddpg, 'LineWidth', 1.6);
yline(eps_reg, 'k--', 'LineWidth', 0.6);
grid on; axis square;
set(gca,'YScale','log');
legend('ST: ||x||_2','ST+DDPG: ||x||_2', sprintf('\\epsilon_x = %.0e', eps_reg), 'Location','northeast');
title('State norm convergence', 'FontSize',16);
xlabel('Time [s]', FontSize=14, FontWeight='bold' ); 
ylabel('||x(t)||_2', FontSize=14, FontWeight='bold');

% 2) Sliding variable

figure;
plot(t, S_st, 'LineWidth', 1.6); hold on;
plot(t, s_ddpg, 'LineWidth', 1.6);
grid on; axis square;
xlim([0 8])
legend('ST','ST+DDPG','Location','northeast');
title('Sliding Variable Reaching Dynamics', 'FontSize',16);
ylabel('s', FontSize=14, FontWeight='bold' );
xlabel('Time [s]', FontSize=14, FontWeight='bold' ); 

% 2b) Sliding variable regulation

figure;
plot(t, abs(S_st), 'LineWidth', 1.6); hold on;
plot(t, abs(s_ddpg), 'LineWidth', 1.6);
yline(eps_s, 'k--', 'LineWidth', 0.6);
grid on; axis square;
set(gca,'YScale','log');
legend('ST: |s|', 'ST+DDPG: |s|', sprintf('\\epsilon_s = %.0e', eps_s), 'Location','northeast');
title('Sliding variable convergence', 'FontSize',16);
xlabel('Time [s]', FontSize=14, FontWeight='bold' ); 
ylabel('|s|', FontSize=14, FontWeight='bold' );

% 3) Control input

figure;
plot(t, U_st, 'LineWidth', 1.6); hold on;
plot(t, u_ddpg, 'LineWidth', 1.6);
grid on; axis square;
xlim([0 8])
legend('ST','ST+DDPG','Location','northeast');
title('Control Effort Comparison', 'FontSize',16);
xlabel('Time [s]', FontSize=14, FontWeight='bold' ); 
ylabel('u [N]', FontSize=14, FontWeight='bold' );

% 4) Gain evolution

figure;
plot(t, k1_ddpg, 'LineWidth', 1.6); hold on;
plot(t, k2_ddpg, 'LineWidth', 1.6);
grid on; axis square;
ylim([0 21]); xlim([0 8])
legend('k_1','k_2','Location','northeast');
title('Dynamic Tuning of Super-Twisting Gains', 'FontSize',16);
xlabel('Time [s]', FontSize=14, FontWeight='bold' ); 
ylabel('Gains', FontSize=14, FontWeight='bold' );

% --- Metrics ---

uMax_st   = max(abs(U_st));
uMax_ddpg = max(abs(u_ddpg));

Ju_st   = trapz(t, U_st.^2);
Ju_ddpg = trapz(t, u_ddpg.^2);

Js_st   = trapz(t, S_st.^2);
Js_ddpg = trapz(t, s_ddpg.^2);

T_reg_impr    = compute_impr(t_reg_st,   t_reg_ddpg);
T_reg_s_impr  = compute_impr(t_reg_s_st, t_reg_s_ddpg);
uMax_impr     = compute_impr(uMax_st, uMax_ddpg);
Ju_impr       = compute_impr(Ju_st,   Ju_ddpg);
Js_impr       = compute_impr(Js_st,   Js_ddpg);

fprintf('\n=============================================================================================\n');
fprintf('PERFORMANCE METRICS: ST vs ST+DDPG\n');
fprintf('Horizon: T = %.2f s | Ts = %.3f s | Samples = %d\n', t(end), Ts, length(t))
fprintf('Positive percentage indicates improvement of ST+DDPG relative to the baseline ST controller\n');
fprintf('---------------------------------------------------------------------------------------------\n');
fprintf('Regulation time t_reg  [s]            : ST = %.3f | DDPG = %.3f | Impr = %.2f%%\n', ...
        t_reg_st, t_reg_ddpg, T_reg_impr);
fprintf('Regulation time t_reg_s  [s]          : ST = %.3f | DDPG = %.3f | Impr = %.2f%%\n', ...
        t_reg_s_st, t_reg_s_ddpg, T_reg_s_impr);
fprintf('Max |u| [N]                           : ST = %.2f | DDPG = %.2f | Impr = %.2f%%\n', ...
        uMax_st, uMax_ddpg, uMax_impr);
fprintf('Integral ∫ u^2 dt [N^2 s]             : ST = %.3e | DDPG = %.3e | Impr = %.2f%%\n', ...
        Ju_st, Ju_ddpg, Ju_impr);
fprintf('Integral ∫ s^2 dt                     : ST = %.3e | DDPG = %.3e | Impr = %.2f%%\n', ...
        Js_st, Js_ddpg, Js_impr);
fprintf('=============================================================================================\n\n');

%% --- Improvement function ---

function p = compute_impr(st, ddpg)
    if st == 0 || isnan(st)
        p = NaN;
    else
        p = 100 * (st - ddpg) / st;
    end
end

%% SUPER-TWISTING FUNCTION (ST gains are CONSTANT over the whole run)

function [x_next, s_val, u_total, k1, k2] = super_twisting(x)

    % Plant parameters

    m  = 4.0;       % mass
    g  = 9.81;      % gravity acceleration
    d  = 10;        % damping coefficient
    Ts = 0.01;      % sampling time
    T_up = 0.0001;  % euler integration step for plant dynamics

    c  = 1.2;       % sliding surface gain

    % --- Gain mapping settings (linear in |x1|) ---

    x1_max_map = 3.0;       % max |x1| in your interval
    k1_min = 4.0;  k1_max = 7.0;
    k2_min = 5.0;  k2_max = 9.0;

    k  = 30;                % linear spring term
    k3 = 1.0;               % cubic spring term
    mu = 0.015;             % rolling friction coefficient
    f_rolling = mu*m*g;     % rolling friction force
    v_s = 0.5;              % tanh coefficient

    epsilon = 0.02;         % Boundary layer width
    u_max   = 150.0;        % max control input

    % States
    x1 = x(1);
    x2 = x(2);

    % --- FREEZE gains based on INITIAL |x1| (constant thereafter) ---
    persistent k1_const k2_const gains_set
    if isempty(gains_set) || ~gains_set
        x1_abs = abs(x1);
        x1_abs = min(max(x1_abs, 0.0), x1_max_map);   % clamp
        alpha  = x1_abs / x1_max_map;                 % in [0,1]

        k1_const = k1_min + (k1_max - k1_min) * alpha;
        k2_const = k2_min + (k2_max - k2_min) * alpha;

        gains_set = true;
    end
    k1 = k1_const;
    k2 = k2_const;

    % Sliding variable
    s_val = x2 + c * x1;

    % Equivalent control
    u_eq = (d-c*m)*x2 + k*x1 + k3*x1^3 + f_rolling*tanh(x2/v_s);

    % Super-Twisting internal state
    persistent v
    if isempty(v)
        v = 0.0;
    end

    smooth_sign = s_val / sqrt(s_val^2 + epsilon^2);

    % Super-Twisting law
    u_st = -k1 * sqrt(abs(s_val)) * smooth_sign + v;

    % Integrator for v
    v = v - k2 * smooth_sign * Ts;

    % Total control input
    u_total = u_eq + u_st;
    u_total = max(-u_max, min(u_max, u_total)); % clamping

    % Plant update (Euler integration, finer timescale than Ts)

    n_sub = round(Ts / T_up);

    x1_curr = x1;
    x2_curr = x2;

    for j = 1:n_sub
        x1_dot = x2_curr;
        x2_dot = (u_total - d*x2_curr - k*x1_curr - k3*x1_curr^3 ...
                - f_rolling*tanh(x2_curr/v_s)) / m;

        x1_curr = x1_curr + T_up * x1_dot;
        x2_curr = x2_curr + T_up * x2_dot;
    end

    x_next = [x1_curr; x2_curr];
end
