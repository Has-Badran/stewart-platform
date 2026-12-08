function J = jacobian_function(A,B_Global,P)

% 1. Initialize  

J = zeros(6,6);

% 2. Calculate Jacobian for Each Leg

for i = 1:6

    legVector = B_Global(:,i) - A(:,i);

    L = norm(legVector);

    % Check
    if L == 0
        error('Leg length cannot be zero.');
    end

    u = legVector / L;

    r = B_Global(:,i) - P;

    % Jacobian Row
    J(i,:) = [u' cross(r,u)'];

end

end
