%% 1- Implicit Expansion: Incorrect Vector Dimensions

% MATLAB can expand a row vector and a column vector into a 3x3 array.

A_row = [10 20 30];
B_col = [1; 2; 3];

C = A_row + B_col;


% Problem:
% P was defined as a 1x3 row vector instead of a 3x1 column vector.
% Adding it to R*b caused implicit expansion and produced a 3x3 matrix.
% Consequently, norm() calculated a matrix norm instead of a 3D vector length.

P_wrong = [30 20 130];
R = eye(3);
b = [120; 0; 0];

B_Global_wrong = P_wrong + R*b;
wrong_size = size(B_Global_wrong);


% Correction:
% Define P as a 3x1 column vector.

P = [30; 20; 130];

B_Global = P + R*b;
correct_size = size(B_Global);


% Calculate the correct vector length.

a = [200; 0; 0];

actuator_length = norm(B_Global - a);


% Additional implicit expansion example.

D = [10 20 30];
F = [1; 2; 3];

G = D + F;


%% 2- Array Preallocation

% Without preallocation, MATLAB expands the array as new elements are added.
% Repeated resizing can reduce performance.

% First iteration: L contains one element.
% Second iteration: L expands to two elements.
% Third iteration: L expands to three elements.
% This continues until all elements are stored.

% Preallocation creates the array with its required size before the loop.
% This avoids repeated memory allocation.

actuator_lengths = zeros(1,6);

