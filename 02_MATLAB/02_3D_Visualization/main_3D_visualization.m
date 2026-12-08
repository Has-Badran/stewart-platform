%% 1- Base Geometry

Rb = 2.6;

alpha = [112 188 232 308 352 68]; % alpha = [90+22, 210-22, 210+22,330-22, 330+22, 90-22];

A = [Rb*cosd(alpha);
    Rb*sind(alpha);
    zeros(1,6)];


%% 2- Moving Platform Geometry

Ra = 1.6;

beta = [44 136 164 256 284 16];  % beta = [30+14, 150-14, 150+14,270-14, 270+14, 30-14];

B = [Ra*cosd(beta);
    Ra*sind(beta);
    zeros(1,6)];


%% 3- Platform Pose

P = [0; 0; 3];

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

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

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

X_new = 0;
Y_new = 0;
Z_new = 3;

P_new = [X_new; Y_new; Z_new];


% New Platform Orientation

phi_new = 0;
theta_new = 0;
psi_new = 0;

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