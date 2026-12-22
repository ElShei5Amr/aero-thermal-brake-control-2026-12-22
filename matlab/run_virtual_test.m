function run_virtual_test()
%% Aero-Thermal Coupled Dynamic Brake-by-Wire & Pitch-Aware Slip Control
% Virtual Physics A/B Test: Baseline (Fixed Bias + Reactive ABS) vs.
% Novel ATP-BBW (Aero-Thermal Predictive Brake-by-Wire + Optimal Slip Control)
%
% Compatible with both MATLAB (R2020b+) and GNU Octave (6.0+).
% Models:
%   1. Longitudinal vehicle dynamics + dynamic weight transfer
%   2. Speed-squared aerodynamics + pitch-induced Center-of-Pressure shift
%   3. Pacejka Magic Formula longitudinal tire model with load sensitivity
%   4. Coupled convective + radiative brake rotor thermal model & pad fade

clc;

fprintf('=================================================================\n');
fprintf('  GT3 Aero-Thermal Braking Virtual Physics Simulation (A/B Test)\n');
fprintf('=================================================================\n\n');

%% 1. Vehicle, Tire, Aero & Thermal Parameters (GT3 Benchmark)
p.m       = 1320.0;     % Vehicle mass with driver & fuel [kg]
p.g       = 9.81;       % Gravity [m/s^2]
p.L       = 2.46;       % Wheelbase [m]
p.a       = 1.40;       % CG to front axle [m] (43% static front weight)
p.b       = p.L - p.a;  % CG to rear axle [m] (57% static rear weight)
p.h_cg    = 0.46;       % CG height [m]

% Aerodynamics (GT3 high-downforce trim)
p.rho     = 1.225;      % Air density at sea level [kg/m^3]
p.CdA     = 1.05;       % Drag area [m^2]
p.ClA     = 2.45;       % Downforce area [m^2]
p.cop_0   = 0.44;       % Static aero balance (fraction on front axle)
p.k_pitch = 0.008;      % Pitch-induced CoP forward shift per m/s^2 decel

% Tire (Pacejka '94 dry racing slick + load sensitivity)
p.B       = 10.5;       % Stiffness factor
p.C       = 1.90;       % Shape factor
p.E       = 0.97;       % Curvature factor
p.mu0     = 1.62;       % Nominal peak friction coefficient
p.k_load  = 1.8e-5;     % Load sensitivity [1/N]
p.Rw      = 0.34;       % Effective tire radius [m]
p.Iw      = 1.45;       % Wheel + rotor rotational inertia per axle [kg*m^2]

% Thermal Brake Model (Ventilated iron/carbon-composite GT3 rotors, per axle)
p.m_rot_f = 16.0;       % Front rotors mass (pair) [kg]
p.m_rot_r = 12.0;       % Rear rotors mass (pair) [kg]
p.cp_rot  = 490.0;      % Specific heat capacity [J/(kg*K)]
p.T_amb   = 30.0;       % Ambient air temperature [degC]
p.h_conv0 = 28.0;       % Base convective coeff [W/(m^2*K)]
p.A_rot_f = 0.36;       % Front rotor effective cooling area [m^2]
p.A_rot_r = 0.28;       % Rear rotor effective cooling area [m^2]
p.eps_rad = 0.78;       % Rotor thermal emissivity
p.sigma   = 5.67037e-8; % Stefan-Boltzmann constant [W/(m^2*K^4)]

% Hydraulic / Actuator limits
p.T_max_f = 5200.0;     % Max front brake torque [Nm]
p.T_max_r = 3800.0;     % Max rear brake torque [Nm]
p.tau_hyd = 0.025;      % Hydraulic actuator time constant [s]

%% 2. Simulate 5 Consecutive Heavy Braking Zones (300 km/h -> 75 km/h)
% Separated by 18 s cooling straights to induce realistic thermal fade
n_zones = 5;
v_entry = 300.0 / 3.6;  % 83.33 m/s
v_exit  =  75.0 / 3.6;  % 20.83 m/s
t_cool  = 18.0;         % Straight cooling duration [s]

res_base = run_stint(p, 'baseline', n_zones, v_entry, v_exit, t_cool);
res_atp  = run_stint(p, 'atp_bbw',  n_zones, v_entry, v_exit, t_cool);

%% 3. Print Quantitative Comparison
fprintf('--- Per-Zone Braking Distance & Thermal Comparison ---\n');
fprintf('%-6s | %-11s | %-11s | %-10s | %-11s | %-11s\n', ...
        'Zone', 'Base Dist', 'ATP Dist', 'Delta', 'Base Tf_pk', 'ATP Tf_pk');
fprintf('%-6s | %-11s | %-11s | %-10s | %-11s | %-11s\n', ...
        '', '[m]', '[m]', '[m]', '[degC]', '[degC]');
fprintf('-----------------------------------------------------------------\n');

for z = 1:n_zones
    d_diff = res_atp.dist(z) - res_base.dist(z);
    fprintf('  #%d   | %9.2f   | %9.2f   | %+8.2f   | %9.1f   | %9.1f\n', ...
            z, res_base.dist(z), res_atp.dist(z), d_diff, ...
            res_base.Tf_peak(z), res_atp.Tf_peak(z));
end

total_base_dist = sum(res_base.dist);
total_atp_dist  = sum(res_atp.dist);
total_base_time = sum(res_base.time);
total_atp_time  = sum(res_atp.time);

fprintf('\n--- 5-Zone Stint Summary ---\n');
fprintf('Total Braking Distance : Baseline = %.2f m | ATP-BBW = %.2f m (%.2f m saved, %.2f%%)\n', ...
        total_base_dist, total_atp_dist, total_base_dist - total_atp_dist, ...
        100 * (total_base_dist - total_atp_dist) / total_base_dist);
fprintf('Total Braking Time     : Baseline = %.3f s | ATP-BBW = %.3f s (%.3f s saved)\n', ...
        total_base_time, total_atp_time, total_base_time - total_atp_time);
fprintf('Peak Deceleration      : Baseline = %.2f g | ATP-BBW = %.2f g\n', ...
        res_base.max_decel_g, res_atp.max_decel_g);
fprintf('Peak Front Rotor Temp  : Baseline = %.1f C | ATP-BBW = %.1f C\n', ...
        max(res_base.Tf_peak), max(res_atp.Tf_peak));
fprintf('ABS Sawtooth Events    : Baseline = %d     | ATP-BBW = %d\n', ...
        res_base.abs_events, res_atp.abs_events);

%% 4. Save CSV Telemetry for Inspection
out_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
csv_path = fullfile(out_dir, 'ab_test_summary.csv');
fid = fopen(csv_path, 'w');
fprintf(fid, 'zone,base_dist_m,atp_dist_m,dist_saved_m,base_time_s,atp_time_s,base_Tf_peak_C,atp_Tf_peak_C\n');
for z = 1:n_zones
    fprintf(fid, '%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f\n', ...
            z, res_base.dist(z), res_atp.dist(z), res_base.dist(z) - res_atp.dist(z), ...
            res_base.time(z), res_atp.time(z), res_base.Tf_peak(z), res_atp.Tf_peak(z));
end
fclose(fid);
fprintf('\nSaved summary CSV to: %s\n', csv_path);
end

%% ========================================================================
%  Local Physics & Controller Functions
% =========================================================================

function res = run_stint(p, mode, n_zones, v_entry, v_exit, t_cool)
    dt = 0.002; % 500 Hz physics integration step
    Tf = p.T_amb + 120.0; % Warmed-up initial front rotor temp [degC]
    Tr = p.T_amb + 100.0; % Warmed-up initial rear rotor temp [degC]

    res.dist       = zeros(1, n_zones);
    res.time       = zeros(1, n_zones);
    res.Tf_peak    = zeros(1, n_zones);
    res.max_decel_g = 0;
    res.abs_events = 0;

    for z = 1:n_zones
        v  = v_entry;
        wf = v / p.Rw; % Front wheel angular velocity [rad/s]
        wr = v / p.Rw; % Rear wheel angular velocity [rad/s]
        x  = 0.0;
        t  = 0.0;
        ax = 0.0;
        Tb_f = 0.0;
        Tb_r = 0.0;
        abs_flag_f = false;
        abs_flag_r = false;

        while v > v_exit && t < 15.0
            % 1. Aerodynamic forces (speed-squared + pitch CoP shift)
            q_dyn = 0.5 * p.rho * v^2;
            F_drag = q_dyn * p.CdA;
            F_down = q_dyn * p.ClA;
            decel = max(0.0, -ax);
            cop_f = min(0.62, p.cop_0 + p.k_pitch * decel);
            F_down_f = F_down * cop_f;
            F_down_r = F_down * (1.0 - cop_f);

            % 2. Dynamic vertical axle loads
            Fz_f = (p.m * p.g * (p.b / p.L)) + F_down_f + (p.m * decel * p.h_cg / p.L);
            Fz_r = (p.m * p.g * (p.a / p.L)) + F_down_r - (p.m * decel * p.h_cg / p.L);
            Fz_f = max(200.0, Fz_f);
            Fz_r = max(200.0, Fz_r);

            % 3. Wheel slip ratios (positive under braking)
            kappa_f = max(-0.2, min(1.0, (v - wf * p.Rw) / max(v, 1.0)));
            kappa_r = max(-0.2, min(1.0, (v - wr * p.Rw) / max(v, 1.0)));

            % 4. Pacejka tire longitudinal braking force
            Fx_f = pacejka_fx(kappa_f, Fz_f, p);
            Fx_r = pacejka_fx(kappa_r, Fz_r, p);

            % 5. Thermal pad friction fade factor mu_pad(T)
            fade_f = pad_fade(Tf);
            fade_r = pad_fade(Tr);

            % 6. Controller: Baseline vs. ATP-BBW
            if strcmp(mode, 'baseline')
                % Fixed mechanical bias 63% F / 37% R + reactive threshold ABS
                bias_f = 0.63;
                T_total_cmd = 6800.0;
                T_cmd_f = bias_f * T_total_cmd;
                T_cmd_r = (1.0 - bias_f) * T_total_cmd;

                % Reactive ABS (dumps pressure when slip > 0.125)
                if kappa_f > 0.125
                    abs_flag_f = true;
                    res.abs_events = res.abs_events + 1;
                elseif kappa_f < 0.065
                    abs_flag_f = false;
                end
                if kappa_r > 0.125
                    abs_flag_r = true;
                    res.abs_events = res.abs_events + 1;
                elseif kappa_r < 0.065
                    abs_flag_r = false;
                end

                if abs_flag_f, T_cmd_f = 0.25 * T_cmd_f; end
                if abs_flag_r, T_cmd_r = 0.25 * T_cmd_r; end
            else
                % ATP-BBW: Aero-Thermal Predictive Brake-by-Wire + Optimal Slip
                kappa_opt = 0.095; % Target peak of Pacejka curve
                mu_est_f = max(0.8, p.mu0 - p.k_load * Fz_f);
                mu_est_r = max(0.8, p.mu0 - p.k_load * Fz_r);

                % Optimal axle torque from instantaneous load & tire capacity
                T_opt_f = Fz_f * mu_est_f * p.Rw;
                T_opt_r = Fz_r * mu_est_r * p.Rw;

                % Sliding-mode slip trim to hold kappa near kappa_opt
                trim_f = 1.0 + 2.2 * (kappa_opt - kappa_f);
                trim_r = 1.0 + 2.2 * (kappa_opt - kappa_r);

                % Inverse thermal fade compensation
                T_cmd_f = (T_opt_f * trim_f) / max(0.55, fade_f);
                T_cmd_r = (T_opt_r * trim_r) / max(0.55, fade_r);
            end

            T_cmd_f = min(p.T_max_f, max(0.0, T_cmd_f));
            T_cmd_r = min(p.T_max_r, max(0.0, T_cmd_r));

            % Actuator first-order lag + actual pad fade
            Tb_f = Tb_f + (dt / p.tau_hyd) * (T_cmd_f - Tb_f);
            Tb_r = Tb_r + (dt / p.tau_hyd) * (T_cmd_r - Tb_r);
            T_act_f = Tb_f * fade_f;
            T_act_r = Tb_r * fade_r;

            % 7. Vehicle & wheel equations of motion
            ax = -(Fx_f + Fx_r + F_drag) / p.m;
            dwf = (Fx_f * p.Rw - T_act_f) / p.Iw;
            dwr = (Fx_r * p.Rw - T_act_r) / p.Iw;

            v  = max(0.0, v + ax * dt);
            wf = max(0.0, wf + dwf * dt);
            wr = max(0.0, wr + dwr * dt);
            x  = x + v * dt;
            t  = t + dt;

            res.max_decel_g = max(res.max_decel_g, -ax / p.g);

            % 8. Coupled rotor thermal update (frictional heat - convection - radiation)
            Q_in_f = T_act_f * wf;
            Q_in_r = T_act_r * wr;
            [Tf, Tr] = update_rotor_temps(Tf, Tr, Q_in_f, Q_in_r, v, dt, p);
            res.Tf_peak(z) = max(res.Tf_peak(z), Tf);
        end

        res.dist(z) = x;
        res.time(z) = t;

        % Straight cooling phase at ~240 km/h average speed
        if z < n_zones
            n_cool_steps = round(t_cool / 0.05);
            for k = 1:n_cool_steps
                [Tf, Tr] = update_rotor_temps(Tf, Tr, 0.0, 0.0, 66.0, 0.05, p);
            end
        end
    end
end

function Fx = pacejka_fx(kappa, Fz, p)
    k_abs = abs(kappa);
    mu_peak = max(0.8, p.mu0 - p.k_load * Fz);
    D = mu_peak * Fz;
    Bx = p.B * k_abs;
    Fx = D * sin(p.C * atan(Bx - p.E * (Bx - atan(Bx))));
    if kappa < 0
        Fx = -Fx;
    end
end

function f = pad_fade(T_degC)
    % Smooth thermal fade curve: nominal 1.0 up to 580 C, dropping to ~0.72 at 900 C
    if T_degC <= 580.0
        f = 1.0;
    else
        f = max(0.65, 1.0 - 0.00088 * (T_degC - 580.0));
    end
end

function [Tf_new, Tr_new] = update_rotor_temps(Tf, Tr, Qf, Qr, v, dt, p)
    % Speed-dependent forced convection + Stefan-Boltzmann radiation
    h_conv = p.h_conv0 * (1.0 + 0.045 * v);
    Tf_K = Tf + 273.15;
    Tr_K = Tr + 273.15;
    Tamb_K = p.T_amb + 273.15;

    Q_loss_f = h_conv * p.A_rot_f * (Tf - p.T_amb) + ...
               p.eps_rad * p.sigma * p.A_rot_f * (Tf_K^4 - Tamb_K^4);
    Q_loss_r = h_conv * p.A_rot_r * (Tr - p.T_amb) + ...
               p.eps_rad * p.sigma * p.A_rot_r * (Tr_K^4 - Tamb_K^4);

    Tf_new = Tf + dt * (Qf - Q_loss_f) / (p.m_rot_f * p.cp_rot);
    Tr_new = Tr + dt * (Qr - Q_loss_r) / (p.m_rot_r * p.cp_rot);
end
