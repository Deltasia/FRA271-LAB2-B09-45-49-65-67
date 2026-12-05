%% make_report_char.m
% Single-panel characteristic graphs (Sign-Magnitude, PWM 2 kHz, duty 20..100 %) for the report:
%   C1 speed-torque, C2 current-torque, C3 power-torque, C4 efficiency-torque
% Uses characteristic/characteristic_points.csv (motor_characteristic.m). Output: report_figures/

clear; close all;
here = fileparts(mfilename('fullpath'));
P = readtable(fullfile(here, 'characteristic', 'characteristic_points.csv'));
outDir = fullfile(here, 'report_figures');
F = 2000; R = 2.32; rpm = 60 / (2*pi);
q = P(P.Freq_Hz == F & P.turns == 1, :);
duties = q.Duty_pct';
ramp = interp1([0 1], [0.72 0.83 0.95; 0.04 0.18 0.42], linspace(0, 1, numel(duties)));
style = @(ax) set(ax, 'Box', 'off', 'TickDir', 'out', 'GridAlpha', 0.12, 'FontSize', 11);
mk = @(i) 0;
ink = [0.2 0.2 0.2];

names = {'C1_speed_torque', 'C2_current_torque', 'C3_power_torque', 'C4_efficiency_torque'};
ylab  = {'Speed (rpm)', 'Current (A)', 'Output power P_{out} (W)', 'Efficiency \eta (%)'};
for p = 1:4
    fig = figure('Color', 'w', 'Position', [60 60 900 560], 'Visible', 'off');
    ax = axes; hold on; grid on; style(ax);
    for j = 1:height(q)
        tau = linspace(0, q.Ts(j), 300)';
        om = q.w0(j) * (1 - tau / q.Ts(j));
        I = q.I0(j) + (q.Is(j) - q.I0(j)) * tau / q.Ts(j);
        Po = tau .* om; eta = 100 * Po ./ (q.V(j) * I);
        y = {om * rpm, I, Po, eta};
        plot(tau, y{p}, 'Color', ramp(j, :), 'LineWidth', 1.7, 'DisplayName', sprintf('%d %% (%.1f V)', q.Duty_pct(j), q.V(j)));
        if j == height(q)                          % annotate the 12 V curve
            switch p
                case 1
                    plot([0 q.Ts(j)], [q.w0(j) * rpm 0], 'o', 'Color', ramp(j, :), 'MarkerFaceColor', 'w', 'MarkerSize', 7, 'HandleVisibility', 'off');
                    text(0.004, q.w0(j) * rpm + 90, sprintf('\\omega_{NL} = %.0f rpm (%.1f rad/s)', q.w0(j) * rpm, q.w0(j)), 'Color', ink, 'FontSize', 10);
                    text(q.Ts(j), 120, sprintf('\\tau_{ST}\n%.3f N·m', q.Ts(j)), 'Color', ink, 'FontSize', 10, 'HorizontalAlignment', 'right');
                case 2
                    plot([0 q.Ts(j)], [q.I0(j) q.Is(j)], 'o', 'Color', ramp(j, :), 'MarkerFaceColor', 'w', 'MarkerSize', 7, 'HandleVisibility', 'off');
                    text(0.004, q.I0(j) - 0.25, sprintf('i_{NL} = %.2f A', q.I0(j)), 'Color', ink, 'FontSize', 10);
                    text(q.Ts(j), q.Is(j) + 0.25, sprintf('i_{ST} = %.2f A at \\tau_{ST} = %.3f N·m', q.Is(j), q.Ts(j)), 'Color', ink, 'FontSize', 10, 'HorizontalAlignment', 'right');
                    text(0.03, 3.6, sprintf('\\tau = K_m i : K_m = 0.0457 N·m/A (\\tau_{ST}/i_{ST}, 70 stall trials)\nK_b = 0.0443 V·s/rad (no load) -> K_m \\approx K_b'), 'Color', ink, 'FontSize', 10);
                case 3
                    [pm, ip] = max(Po);
                    plot(tau(ip), pm, 'o', 'Color', ramp(j, :), 'MarkerFaceColor', 'w', 'MarkerSize', 7, 'HandleVisibility', 'off');
                    plot([tau(ip) tau(ip)], [0 pm], ':', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
                    text(tau(ip), pm + 0.7, sprintf('P_{max} = \\tau_{ST}\\omega_{NL}/4 = %.1f W at \\tau_{ST}/2 = %.3f N·m, %.0f rpm', pm, tau(ip), om(ip) * rpm), 'Color', ink, 'FontSize', 10, 'HorizontalAlignment', 'center');
                case 4
                    [em, ie] = max(eta);
                    plot(tau(ie), em, 'o', 'Color', ramp(j, :), 'MarkerFaceColor', 'w', 'MarkerSize', 7, 'HandleVisibility', 'off');
                    plot([tau(ie) tau(ie)], [0 em], '--', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
                    [~, ip] = max(Po);
                    plot([tau(ip) tau(ip)], [0 eta(ip)], ':', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
                    text(tau(ie) + 0.004, em + 3, sprintf('Rated point (peak \\eta = %.1f %%)\n\\tau_L = %.3f N·m, %.0f rpm, %.2f A', em, tau(ie), om(ie) * rpm, I(ie)), 'Color', ink, 'FontSize', 10);
                    text(tau(ip) + 0.003, 8, sprintf('max power point\n\\eta = %.1f %%', eta(ip)), 'Color', ink, 'FontSize', 10);
            end
        end
    end
    xlabel('Load torque \tau_L (N·m)'); ylabel(ylab{p}); xlim([0 0.25]);
    lg = legend('Location', 'eastoutside'); title(lg, 'Duty (v_{in})');
    title(sprintf('Sign-Magnitude, PWM 2 kHz, V_{dd} = 12 V'), 'FontWeight', 'normal');
    exportgraphics(fig, fullfile(outDir, [names{p} '.png']), 'Resolution', 170); close(fig);
end
fprintf('done\n');
