function [dqdt,tau] = Manipulator_Dynamics(t, q, m1, m2, l1, l2, g, Kp, Ki, Kd, q_desired)
    
    % States (q is 6x1: [q1, q2, q1dot, q2dot, e_int1, e_int2])
    q1     = q(1);
    q2     = q(2);
    q1dot  = q(3);
    q2dot  = q(4);
    e_int  = [q(5); q(6)]; % Integral error is read from the state vector
    
    % Mass matrix
    M11 = (m1 + m2) * l1^2 + m2 * l2 * (l2 + 2 * l1 * cos(q2));
    M12 = m2 * l2 * (l2 + l1 * cos(q2));
    M22 = m2 * l2^2;
    M   = [M11, M12; M12, M22];
    
    % Coriolis matrix
    C11 = -m2 * l1 * l2 * sin(q2) * q2dot;
    C12 = -m2 * l1 * l2 * sin(q2) * (q1dot + q2dot);
    C21 = 0; 
    C   = [C11, C12; C21, -C11]; 
    
    % Gravity
    G1 = m1 * l1 * g * cos(q1) + m2 * g * (l2 * cos(q1 + q2) + l1 * cos(q1));
    G2 = m2 * g * l2 * cos(q1 + q2);
    G  = [G1; G2];
    
    % Control law
    e     = q_desired - [q1; q2]; % Current error
    u1 = Kp(1) * e(1) - Kd(1) * q1dot + Ki(1) * e_int(1);
    u2 = Kp(2) * e(2) - Kd(2) * q2dot + Ki(2) * e_int(2);
    tau = [u1; u2];
    
    % Dynamics: M*qddot + C*qdot + G = tau
    qddot = M \ (tau - (C * [q1dot; q2dot]) - G);
    
    % dqdt is 6x1: [q1dot; q2dot; qddot1; qddot2; e1; e2]
    dqdt = [q1dot; q2dot; qddot(1); qddot(2); e(1); e(2)];
    
end