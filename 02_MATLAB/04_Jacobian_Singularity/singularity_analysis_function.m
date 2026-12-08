function results = singularity_analysis_function(J,Lc)

%% 1. Check Inputs

if ~isnumeric(J) || ~isequal(size(J),[6 6]) || any(~isfinite(J(:)))
    error('Jacobian must be a finite 6x6 numeric matrix.');
end

if ~isscalar(Lc) || ~isfinite(Lc) || Lc <= 0
    error('Characteristic length must be a positive finite number.');
end

%% 2. Scale Jacobian Matrix

S = diag([1 1 1 1/Lc 1/Lc 1/Lc]);

J_scaled = J*S;

results.scaledJacobian = J_scaled;

%% 3. Calculate Determinants

results.detJ = det(J);

results.detJ_scaled = det(J_scaled);

%% 4. Calculate Singular Values

singularValues = svd(J_scaled);

results.singularValues = singularValues;

results.sigmaMax = singularValues(1);

results.sigmaMin = singularValues(end);

%% 5. Calculate Condition Number

results.conditionNumber = cond(J_scaled);

%% 6. Calculate Normalized Singular Value Ratio

results.eta = results.sigmaMin / results.sigmaMax;

%% 7. Define Warning Threshold

results.etaThreshold = 0.01;

%% 8. Determine Singularity Status

if results.eta <= eps
    results.status = 'Singular';

elseif results.eta <= results.etaThreshold
    results.status = 'Near Singular';

else
    results.status = 'No Near-Singularity Warning';
end

end
