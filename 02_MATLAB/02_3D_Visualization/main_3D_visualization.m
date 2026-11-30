%% 1- Base Geometry

Rb = 200;

alpha = [0 60 120 180 240 300];

A = [Rb*cosd(alpha);
    Rb*sind(alpha);
    zeros(1,6)];


%% 2- Moving Platform Geometry

Ra = 120;

beta = [30 90 150 210 270 330];

B = [Ra*cosd(beta);
    Ra*sind(beta);
    zeros(1,6)];


%% 3- Platform Pose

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

L = inverse_kinematics_function(A,B,P,R);

B_Global = P + R*B;


%% 4- 3D Visualization

figure;

hBase = plot3(A(1,[1:6 1]), A(2,[1:6 1]), A(3,[1:6 1]), ...
    'b-o', 'LineWidth', 1.5, 'MarkerSize', 7, ...
    'MarkerFaceColor', 'b');

grid on;
axis equal;

xlabel('X (mm)');
ylabel('Y (mm)');
zlabel('Z (mm)');

view(3);

hold on;

hPlatform = plot3(B_Global(1,[1:6 1]), B_Global(2,[1:6 1]), B_Global(3,[1:6 1]), ...
    'r-o', 'LineWidth', 1.5, 'MarkerSize', 7, ...
    'MarkerFaceColor', 'r');


%% 5- Actuator Connections

hLegs = gobjects(1,6);

for i = 1:6

    hLegs(i) = plot3([A(1,i) B_Global(1,i)], ...
        [A(2,i) B_Global(2,i)], ...
        [A(3,i) B_Global(3,i)], 'm-', 'LineWidth', 1.5);

end


%% 6- Platform Animation

% New Platform Position

X_new = -50;
Y_new = 20;
Z_new = 150;

P_new = [X_new; Y_new; Z_new];


% New Platform Orientation

phi_new = 10;
theta_new = 5;
psi_new = 15;

R_new = [cosd(psi_new)*cosd(phi_new), ...
    cosd(psi_new)*sind(phi_new)*sind(theta_new)-sind(psi_new)*cosd(theta_new), ...
    cosd(psi_new)*sind(phi_new)*cosd(theta_new)+sind(psi_new)*sind(theta_new);

    sind(psi_new)*cosd(phi_new), ...
    sind(psi_new)*sind(phi_new)*sind(theta_new)+cosd(psi_new)*cosd(theta_new), ...
    sind(psi_new)*sind(phi_new)*cosd(theta_new)-cosd(psi_new)*sind(theta_new);

    -sind(phi_new), ...
    cosd(phi_new)*sind(theta_new), ...
    cosd(phi_new)*cosd(theta_new)];


% Calculate New Actuator Lengths and Attachment Points

L_new = inverse_kinematics_function(A,B,P_new,R_new);

B_Global_new = P_new + R_new*B;


% Update Platform

hPlatform.XData = B_Global_new(1,[1:6 1]);
hPlatform.YData = B_Global_new(2,[1:6 1]);
hPlatform.ZData = B_Global_new(3,[1:6 1]);


% Update Actuators

for i = 1:6

    hLegs(i).XData = [A(1,i) B_Global_new(1,i)];
    hLegs(i).YData = [A(2,i) B_Global_new(2,i)];
    hLegs(i).ZData = [A(3,i) B_Global_new(3,i)];

end