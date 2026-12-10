%% 1. Platform Geometry

Rb = 250;
Ra = 200;

alpha = [112 188 232 308 352 68]; % [90+22, 210-22, 210+22,330-22, 330+22, 90-22]

beta  = [44 136 164 256 284 16];  % [30+14, 150-14, 150+14,270-14, 270+14, 30-14]

A = [Rb*cosd(alpha);
    Rb*sind(alpha);
    zeros(1,6)];

B = [Ra*cosd(beta);
    Ra*sind(beta);
    zeros(1,6)];


%% 2. Platform Pose

P = [0; 0; 450];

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

disp('Actuator lengths:');
disp(L);

for i = 1:6

    fprintf('Actuator %d: %.2f\n', i, L(i));

end
