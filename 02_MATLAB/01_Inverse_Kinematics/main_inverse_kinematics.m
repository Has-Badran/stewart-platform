%% 1. Platform Geometry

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


%% 2. Platform Pose

P = [0; 0; 150];

phi = 0;
theta = 0;
psi = 0;

R = [cosd(psi)*cosd(phi), ...
    cosd(psi)*sind(phi)*sind(theta)-sind(psi)*cosd(theta), ...
    cosd(psi)*sind(phi)*cosd(theta)+sind(psi)*sind(theta);

    sind(psi)*cosd(phi), ...
    sind(psi)*sind(phi)*sind(theta)+cosd(psi)*cosd(theta), ...
    sind(psi)*sind(phi)*cosd(theta)-cosd(psi)*sind(theta);

    -sind(phi), ...
    cosd(phi)*sind(theta), ...
    cosd(phi)*cosd(theta)];
%% 3. Inverse Kinematics Calculation

L = inverse_kinematics_function(A,B,P,R);


%% 4. Display Results

disp('Actuator lengths (mm):');
disp(L);

for i = 1:6

    fprintf('Actuator %d: %.2f mm\n', i, L(i));

end

