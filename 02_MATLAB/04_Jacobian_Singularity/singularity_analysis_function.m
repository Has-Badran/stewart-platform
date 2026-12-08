
function results = singularity_analysis_function(J,Lc)

% 1. Check if the inputs correct

if ~isequal(size(J),[6 6])
    error('Jacobian must be a 6x6 matrix.');
end

if ~isscalar(Lc) || Lc <= 0
    error('Characteristic length must be positive.');
end

%% 2. Scale Jacobian Matrix

S = diag([1 1 1 1/Lc 1/Lc 1/Lc]);

J_scaled = J*S;

%% 3. Determinants

results.detJ = det(J);

results.detJ_scaled = det(J_scaled);

%% 4. Singular Values

singularValues = svd(J_scaled);

results.singularValues = singularValues;

results.sigmaMax = max(singularValues);

results.sigmaMin = min(singularValues);

%% 5. Condition Number

results.conditionNumber = cond(J_scaled);

%% 6. Check Singularity

tolerance = 0.0004;

if results.sigmaMin <= tolerance
    results.status = 'Near Singular';
else
    results.status = 'Not Near Singular';
end

end
