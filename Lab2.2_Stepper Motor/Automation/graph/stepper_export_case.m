function tbl = stepper_export_case(D, M, P, caseName, xlsxFile)
%STEPPER_EXPORT_CASE  Put one finished case into the MATLAB Workspace and an Excel file.
%
%   Workspace (base):
%     StepperData.<caseName>  table of the whole data series of that case
%     stepperLast             the most recent case (table)
%   Excel (xlsxFile):
%     sheet "Data"       data series, one row per sample (Ts = 1 ms), with units in names
%     sheet "Metrics"    run results (speed, error, loss step, f at loss ...)
%     sheet "Parameters" drive mode, frequency, acceleration, timing used

caseName = matlab.lang.makeValidName(caseName);

units = {'t_s','phase','f_cmd_Hz','f_echo_Hz','a_cmd_Hz_per_s','mu', ...
         'DIR','EN','w_raw_rad_s','w_cmd_rad_s','w_act_rad_s','rpm_cmd', ...
         'rpm_act','theta_cmd_deg','theta_act_deg','err_deg','err_raw_deg','loss_fullsteps', ...
         'acc_cmd_rad_s2','acc_act_rad_s2','lossFlag','f_at_loss_Hz','loadcell_raw','current_raw','homing_reset', ...
         'duty_cmd_pct','duty_echo_pct'};
names = stepper_log_columns();
cols = cell(1, numel(names));
for k = 1:numel(names), cols{k} = D.(names{k}); end
tbl = table(cols{:}, 'VariableNames', units);

% ---- workspace ----
try
    S = evalin('base', 'StepperData');
    if ~isstruct(S), S = struct(); end
catch
    S = struct();
end
S.(caseName) = tbl;
assignin('base', 'StepperData', S);
assignin('base', 'stepperLast', tbl);

% ---- excel ----
if nargin >= 5 && ~isempty(xlsxFile)
    folder = fileparts(xlsxFile);
    if ~isempty(folder) && ~exist(folder, 'dir'), mkdir(folder); end
    if isfile(xlsxFile), delete(xlsxFile); end
    writetable(tbl, xlsxFile, 'Sheet', 'Data');
    if ~isempty(M)
        writetable(struct2table(M, 'AsArray', true), xlsxFile, 'Sheet', 'Metrics');
    end
    Pt = rmfield(P, 'emu');
    Pt.Mcode = mat2str(Pt.Mcode);
    writetable(struct2table(Pt, 'AsArray', true), xlsxFile, 'Sheet', 'Parameters');
end
end
