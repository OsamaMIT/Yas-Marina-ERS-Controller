function value = clip(value, lowerBound, upperBound)
%CLIP Element-wise saturation with scalar or vector bounds.

    value = min(max(value, lowerBound), upperBound);
end
