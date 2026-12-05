function D = stepper_log_to_struct(L)
%STEPPER_LOG_TO_STRUCT  Convert the logStep array (N x 27 or 1 x 27 x N) to a struct.
names = stepper_log_columns();
if isempty(L)                        % nothing logged
    L = zeros(0, numel(names));
end
if ndims(L) == 3                     % 1 x 27 x N  ->  N x 27
    L = permute(L, [3 2 1]);
end
assert(size(L,2) == numel(names), 'logStep has %d columns, expected %d', size(L,2), numel(names));
D = struct();
for k = 1:numel(names)
    D.(names{k}) = L(:,k);
end
end
