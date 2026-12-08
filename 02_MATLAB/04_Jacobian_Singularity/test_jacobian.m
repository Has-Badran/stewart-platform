
%% 1. Geometry

Rb = 2.6;
Ra = 1.6;

alpha = [112 188 232 308 352 68];
beta  = [44 136 164 256 284 16];

A = [Rb*cosd(alpha);
     Rb*sind(alpha);
     zeros(1,6)];

B = [Ra*cosd(beta);
     Ra*sind(beta);
     zeros(1,6)];


%% 2. Position

P = [0; 0; 3];


%% 3. Orientation

% In degrees

phi = 0;
theta = 0;
psi = 0;


%% 4. Rotation Matrix

R = [cosd(psi)*cosd(phi), ...
    cosd(psi)*sind(phi)*sind(theta)-sind(psi)*cosd(theta), ...
    cosd(psi)*sind(phi)*cosd(theta)+sind(psi)*sind(theta);

    sind(psi)*cosd(phi), ...
    sind(psi)*sind(phi)*sind(theta)+cosd(psi)*cosd(theta), ...
    sind(psi)*sind(phi)*cosd(theta)-cosd(psi)*sind(theta);

    -sind(phi), ...
    cosd(phi)*sind(theta), ...
    cosd(phi)*cosd(theta)];


%% 5. Moving Platform

B_Global = P + R*B;


%% 6. Actuator Lengths

L = zeros(1,6);

for i = 1:6
    L(i) = norm(B_Global(:,i) - A(:,i));
end


%% 7. Jacobian Matrix

J = jacobian_function(A,B_Global,P);


%% 8. Singularity Analysis

% Characteristic Length (m)

Lc = Ra;

results = singularity_analysis_function(J,Lc);


%% 9. Display Results

disp('------------------------------');
disp('       TEST RESULTS');
disp('------------------------------');

disp('Actuator Lengths:');
disp(L);

disp('Jacobian Matrix:');
disp(J);

disp('Jacobian Dimensions:');
disp(size(J));

disp('Scaled Jacobian Matrix:');
disp(results.scaledJacobian);

disp('Original Jacobian Determinant:');
fprintf('%.8f\n', results.detJ);

disp('Scaled Jacobian Determinant:');
fprintf('%.8f\n', results.detJ_scaled);

disp('Singular Values:');
disp(results.singularValues);

disp('Maximum Singular Value:');
fprintf('%.8f\n', results.sigmaMax);

disp('Minimum Singular Value:');
fprintf('%.8f\n', results.sigmaMin);

disp('Condition Number:');
fprintf('%.8f\n', results.conditionNumber);

disp('Normalized Singular Value Ratio (eta):');
fprintf('%.8f\n', results.eta);

disp('Warning Threshold:');
fprintf('%.4f\n', results.etaThreshold);

disp('Singularity Status:');
disp(results.status);
