function requireToolboxes()
%REQUIRETOOLBOXES Fail early if the optimization solver is unavailable.

    if exist('quadprog', 'file') ~= 2
        error('ERS:MissingToolbox', [ ...
            'Optimization Toolbox is required. In MATLAB Online run ', ...
            '"ver" and confirm that Optimization Toolbox is listed.']);
    end
end
