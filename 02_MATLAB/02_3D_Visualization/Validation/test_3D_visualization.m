%% Test 1 - Original Pose

% Geometry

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


% Original Platform Pose

P = [0; 0; 3];

R = eye(3);


% Inverse Kinematics Results

L = inverse_kinematics_function(A,B,P,R);


% Independent Geometrical Calculation

L_check = zeros(1,6);

for i = 1:6

    B_Global = P + R*B(:,i);

    L_check(i) = norm(B_Global - A(:,i));

end


% Comparison

Error = abs(L - L_check);

disp('IK Actuator Lengths:');
disp(L);

disp('Independent Actuator Lengths:');
disp(L_check);

disp('Absolute Errors:');
disp(Error);


%% Test 2 - Translation Only

% New Platform Position

P_trans = [.5; -.8; 1.5];

R_trans = eye(3);


% Inverse Kinematics Results

L_trans = inverse_kinematics_function(A,B,P_trans,R_trans);


% Independent Geometrical Calculation

L_trans_check = zeros(1,6);

for i = 1:6

    B_Global = P_trans + R_trans*B(:,i);

    L_trans_check(i) = norm(B_Global - A(:,i));

end


% Comparison

Error_trans = abs(L_trans - L_trans_check);

disp('Trans - IK Actuator Lengths:');
disp(L_trans);

disp('Trans - Independent Actuator Lengths:');
disp(L_trans_check);

disp('Trans - Absolute Errors:');
disp(Error_trans);


%% Test 3 - Rotation Only

% Platform Position

P_rotation = [0; 0; 150];


% Platform Orientation

phi_rotation = 10;
theta_rotation = 5;
psi_rotation = 15;

R_rotation = [cosd(psi_rotation)*cosd(phi_rotation), ...
    cosd(psi_rotation)*sind(phi_rotation)*sind(theta_rotation)-sind(psi_rotation)*cosd(theta_rotation), ...
    cosd(psi_rotation)*sind(phi_rotation)*cosd(theta_rotation)+sind(psi_rotation)*sind(theta_rotation);

    sind(psi_rotation)*cosd(phi_rotation), ...
    sind(psi_rotation)*sind(phi_rotation)*sind(theta_rotation)+cosd(psi_rotation)*cosd(theta_rotation), ...
    sind(psi_rotation)*sind(phi_rotation)*cosd(theta_rotation)-cosd(psi_rotation)*sind(theta_rotation);

    -sind(phi_rotation), ...
    cosd(phi_rotation)*sind(theta_rotation), ...
    cosd(phi_rotation)*cosd(theta_rotation)];


% Inverse Kinematics Results

L_rotation = inverse_kinematics_function(A,B,P_rotation,R_rotation);


% Independent Geometrical Calculation

L_rotation_check = zeros(1,6);

for i = 1:6

    B_Global = P_rotation + R_rotation*B(:,i);

    L_rotation_check(i) = norm(B_Global - A(:,i));

end


% Comparison

Error_rotation = abs(L_rotation - L_rotation_check);

disp('Rotation - IK Actuator Lengths:');
disp(L_rotation);

disp('Rotation - Independent Actuator Lengths:');
disp(L_rotation_check);

disp('Rotation - Absolute Errors:');
disp(Error_rotation);


%% Test 4 - Combined Translation and Rotation

% Platform Position

P_combined = [30; -20; 180];


% Platform Orientation

phi_combined = 10;
theta_combined = 5;
psi_combined = 15;

R_combined = [cosd(psi_combined)*cosd(phi_combined), ...
    cosd(psi_combined)*sind(phi_combined)*sind(theta_combined)-sind(psi_combined)*cosd(theta_combined), ...
    cosd(psi_combined)*sind(phi_combined)*cosd(theta_combined)+sind(psi_combined)*sind(theta_combined);

    sind(psi_combined)*cosd(phi_combined), ...
    sind(psi_combined)*sind(phi_combined)*sind(theta_combined)+cosd(psi_combined)*cosd(theta_combined), ...
    sind(psi_combined)*sind(phi_combined)*cosd(theta_combined)-cosd(psi_combined)*sind(theta_combined);

    -sind(phi_combined), ...
    cosd(phi_combined)*sind(theta_combined), ...
    cosd(phi_combined)*cosd(theta_combined)];


% Inverse Kinematics Results

L_combined = inverse_kinematics_function(A,B,P_combined,R_combined);


% Independent Geometrical Calculation

L_combined_check = zeros(1,6);

for i = 1:6

    B_Global = P_combined + R_combined*B(:,i);

    L_combined_check(i) = norm(B_Global - A(:,i));

end


% Comparison

Error_combined = abs(L_combined - L_combined_check);

disp('Combined - IK Actuator Lengths:');
disp(L_combined);

disp('Combined - Independent Actuator Lengths:');
disp(L_combined_check);

disp('Combined - Absolute Errors:');
disp(Error_combined);