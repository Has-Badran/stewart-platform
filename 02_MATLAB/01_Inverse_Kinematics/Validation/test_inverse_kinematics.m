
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


%% 4. Matrix Dimensions

disp(size(A));
disp(size(B));
disp(size(P));
disp(size(R));


%% 5. Independent Verification of Actuator 1

B1_Global = P + R*B(:,1);

L1_check = sqrt((B1_Global(1)-A(1,1))^2 + ...
    (B1_Global(2)-A(2,1))^2 + ...
    (B1_Global(3)-A(3,1))^2);

disp(L1_check);


%% 6. Independent Verification of All Actuators

L_check = zeros(1,6);

for i = 1:6

    B_Global = P + R*B(:,i);

    L_check(i) = sqrt(sum((B_Global - A(:,i)).^2));

end

disp('Independent verification:');
disp(L_check);


%% 7. Analytical Verification Using Cosine Law

L_analytical = sqrt(Rb^2 + Ra^2 ...
    - 2*Rb*Ra*cosd(30) + P(3)^2);

disp('Analytical actuator length:');
disp(L_analytical);


%% 8. Difference Between Calculations

disp('Difference between calculations:');
disp(L_check - L);
