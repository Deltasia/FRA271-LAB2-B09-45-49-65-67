%% analyze_noload.m
% Run this after MotorXploer.slx finishes the automatic no-load sequence
% (the sim stops by itself). It uses the 'out' variable in the workspace.
%
% Output (folder noload_YYYYMMDD_HHMMSS):
%   raw_out.mat                   - the full simulation output (raw data)
%   summary_all.csv               - mean/std of each point (round x freq x duty)
%   summary_mean_over_rounds.csv  - mean/std over the 7 rounds
%   noload_plots.png / .fig

if ~exist('out', 'var')
    error('No ''out'' variable. Run MotorXploer.slx (Auto Mode = 1) first.');
end

% noload_parent (set by noload_autosave) = folder for this model's results
if exist('noload_parent', 'var') && isfolder(noload_parent)
    outRoot = noload_parent;
else
    outRoot = fileparts(mfilename('fullpath'));
end
clear noload_parent
outDir = fullfile(outRoot, "noload_" +string(datetime('now','Format','yyyyMMdd_HHmmss')));
mkdir(outDir);
save(fullfile(outDir, 'raw_out.mat'), 'out', '-v7.3');

ls = out.logsout;
vel  = ls.getElement('Motor Angular Velocity').Values;
cur  = ls.getElement('Current (PA1)').Values;
echo = ls.getElement('PWM Range (echo)').Values;
sR   = ls.getElement('seq_round').Values;
sF   = ls.getElement('seq_freq').Values;
sD   = ls.getElement('seq_duty').Values;
sRec = ls.getElement('seq_rec').Values;

% Put everything on the velocity time base
t   = vel.Time;
at  = @(ts) interp1(ts.Time, double(squeeze(ts.Data)), t, 'previous', 'extrap');
V   = double(squeeze(vel.Data));
C   = at(cur);
E   = at(echo);
R   = at(sR);
F   = at(sF);
D   = at(sD);
REC = at(sRec) > 0.5;

% Keep only the recording windows
idx = REC & R > 0;
[g, Round, Freq_Hz, Duty_pct] = findgroups(R(idx), F(idx), D(idx));

S = table(Round, Freq_Hz, Duty_pct);
S.Band         = repmat("Mid", height(S), 1);
S.Band(S.Freq_Hz < 1000)  = "Low";
S.Band(S.Freq_Hz > 5000)  = "High";
S.Vel_mean     = splitapply(@mean, V(idx), g);
S.Vel_std      = splitapply(@std,  V(idx), g);
S.Cur_raw_mean = splitapply(@mean, C(idx), g);
S.Cur_raw_std  = splitapply(@std,  C(idx), g);
S.PWM_echo     = splitapply(@median, E(idx), g);
S.N            = splitapply(@numel, V(idx), g);
S = sortrows(S, {'Round','Freq_Hz','Duty_pct'});
writetable(S, fullfile(outDir, 'summary_all.csv'));

G = groupsummary(S, {'Freq_Hz','Duty_pct'}, {'mean','std'}, {'Vel_mean','Cur_raw_mean'});
writetable(G, fullfile(outDir, 'summary_mean_over_rounds.csv'));

fprintf('Rounds found: %d | Frequencies: %s Hz\n', max(S.Round), mat2str(unique(S.Freq_Hz)'));

%% Plots
freqs = unique(G.Freq_Hz)';
fig = figure('Name','No-load result','Color','w','Position',[100 100 1100 450]);
tiledlayout(1,2);

nexttile; hold on; grid on;
for f = freqs
    q = G(G.Freq_Hz == f, :);
    errorbar(q.Duty_pct, q.mean_Vel_mean, q.std_Vel_mean, '-o', 'DisplayName', sprintf('%d Hz', f));
end
xlabel('Duty cycle (%)'); ylabel('Angular velocity (rad/s)');
title('No-load speed vs duty (mean \pm SD over rounds)'); legend('Location','northwest');

nexttile; hold on; grid on;
for f = freqs
    q = G(G.Freq_Hz == f, :);
    errorbar(q.Duty_pct, q.mean_Cur_raw_mean, q.std_Cur_raw_mean, '-o', 'DisplayName', sprintf('%d Hz', f));
end
xlabel('Duty cycle (%)'); ylabel('Current (raw ADC)');
title('No-load current vs duty (raw ADC)'); legend('Location','northwest');

savefig(fig, fullfile(outDir, 'noload_plots.fig'));
exportgraphics(fig, fullfile(outDir, 'noload_plots.png'), 'Resolution', 200);
fprintf('Saved to %s\n', outDir);
