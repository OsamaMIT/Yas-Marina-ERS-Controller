function D = differenceMatrix(n)
%DIFFERENCEMATRIX First forward difference for a length-n vector.

    row = (1:n-1)';
    D = sparse([row; row], [row; row + 1], ...
        [-ones(n-1, 1); ones(n-1, 1)], n-1, n);
end
