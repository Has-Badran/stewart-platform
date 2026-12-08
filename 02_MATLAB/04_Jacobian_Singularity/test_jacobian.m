%% 1. Geometry

Rb = 200;
Ra = 120;

alpha = [0 60 120 180 240 300];
beta = [30 90 150 210 270 330];

A = [Rb*cosd(alpha);
    Rb*sind(alpha);
    zeros(1,6)];

B = [Ra*cosd(beta);
    Ra*sind(beta);
    zeros(1,6)];


%% 2. Position

P = [10; -5; 150];


%% 3. Orientation

% in degrees

phi = 5;
theta = -3;
psi = 4;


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

% Characteristic Length (mm)

Lc = Ra;

results = singularity_analysis_function(J,Lc);


%% 9. Display Results

disp('------------');
disp('TEST RESULTS');
disp('------------');

disp('Actuator Lengths (mm):');
disp(L);

disp('Jacobian Matrix:');
disp(J);

disp('Jacobian Dimensions:');
disp(size(J));

disp('Original Jacobian Determinant:');
disp(results.detJ);

disp('Scaled Jacobian Determinant:');
disp(results.detJ_scaled);

disp('Minimum Singular Value:');
fprintf('%.4f\n', results.sigmaMin);

disp('Condition Number:');
disp(results.conditionNumber);

disp('Singularity Status:');
disp(results.status);