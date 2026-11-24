
function L = inverseKinematics(A,B,P,R) 

L = zeros(1,6);

for i = 1:6

    B_Global = P + R*B(:,i);

    L(i) = norm(B_Global - A(:,i));

end

end
