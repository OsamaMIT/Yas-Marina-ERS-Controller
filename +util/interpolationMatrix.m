function interpolation = interpolationMatrix(plantS, controlS)
%INTERPOLATIONMATRIX Sparse linear mapping from knots to plant points.

    nPlant = numel(plantS);
    nControl = numel(controlS);
    spacing = controlS(2) - controlS(1);
    left = floor((plantS - controlS(1)) ./ spacing) + 1;
    left = max(1, min(nControl - 1, left));
    fraction = (plantS - controlS(left)) ./ spacing;
    fraction = util.clip(fraction, 0, 1);

    rows = (1:nPlant)';
    interpolation = sparse([rows; rows], [left; left + 1], ...
        [1 - fraction; fraction], nPlant, nControl);
end
