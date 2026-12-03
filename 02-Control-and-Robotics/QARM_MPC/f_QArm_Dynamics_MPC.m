function [tau,Friction, M]   = f_QArm_Dynamics_MPC(pointLoadMass, phi, phi_d, phi_dd)
% Code updated by Leonam Pecly - November 10, 2021
% Based on code provided by Quanser

%%
g = 9.80665;

%% Manipulator parameters:
L1 = 0.1400;
L2 = 0.3500;
L3 = 0.0500;
L4 = 0.2500;
L5 = 0.1500;
beta = atan(L3/L2);

%% Alternate parameters
l1 = L1;                        % lambda 1
l2 = sqrt(L2^2 + L3^2);         % lambda 2
l3 = L4 + L5;                   % lambda 3

theta = phi - [0; pi/2-beta; beta; 0];
theta_d = phi_d;
theta_dd = phi_dd;

%% Dynamic Parameters
m1 = 0.7906;
m2 = 0.4591;
m3 = 0.269;
m4 = 0.257;
mL = pointLoadMass;
I1A = 1.489e-3;
I1L = 1;
I2A = 1.922e-4;
I2L = 9.61e-3;
I3A = 2.679e-4;
I3L = 2.069e-3;
I4A = 5.528e-4;
I4L = 1.12e-3;
% lc1 = l1/3;
% lc2 = l2/2;
% lc3 = L4/2;
% lc4 = L5/2;

lc1 = 0.0399;
lc2 = 0.1071;
lc3 = 0.1561;
lc4 = 0.0998;

%% Dynamic Matrices
% Inertia Matrix
M11 = I1A + m2*(l2 - lc2)^2*cos(theta(2))^2 + I2A*sin(theta(2))^2 + I2L*cos(theta(2))^2 + m3*l2^2*cos(theta(2))^2 + m3*lc3^2*sin(theta(2)+theta(3))^2 - 2*m3*l2*lc3*cos(theta(2))*sin(theta(2)+theta(3))...
    + I3L*sin(theta(2)+theta(3))^2 + I3A*cos(theta(2)+theta(3))^2 + m4*(l3 - lc4)^2*sin(theta(2)+theta(3))^2 + m4*l2^2*cos(theta(2))^2 - 2*m4*(l3-lc4)*l2*cos(theta(2))*sin(theta(2)+theta(3))...
    + I4L*sin(theta(2)+theta(3))^2 + I4A*cos(theta(2)+theta(3))^2 + mL*l3^2*sin(theta(2)+theta(3))^2 + mL*l2^2*cos(theta(2))^2 - 2*mL*l2*l3*cos(theta(2))*sin(theta(2)+theta(3));
M14 = -I4A*cos(theta(2)+theta(3));
M22 = m2*(l2-lc2)^2 + I2L + m3*l2^2+m3*lc3^2 - 2*m3*l2*lc3*sin(theta(3)) + I3L + m4*(l2+l3-lc4)^2 + I4L + mL*l2^2 + mL*l3^2 - 2*mL*l2*l3*sin(theta(3));
M23 = m3*lc3^2 - m3*lc3*l2*sin(theta(3)) + I3L + m4*(l3 - lc4 - l2*sin(theta(3)))*(l3 - lc4) + I4L - mL*(l3^2 - l2*l3*sin(theta(3)));
M32 = m3*lc3^2 - m3*lc3*l2*sin(theta(3)) + I3L + m4*(l3 - lc4 - l2*sin(theta(3)))*(l3 - lc4) + I4L - mL*(l3^2 - l2*l3*sin(theta(3)));
M33 = m3*lc3^2 + I3L + m4*(lc4 - l3)^2 + I4L + mL*l3^2;
M41 = -I4A*cos(theta(2)+theta(3));
M44 = I4A;
M = [M11, 0, 0, M14; 0, M22, M23, 0; 0, M32, M33, 0; M41, 0, 0, M44];

% Coriolis Matrix
B11 = -2*m2*(l2-lc2)^2*sin(theta(2))*cos(theta(2)) + 2*I2A*sin(theta(2))*cos(theta(2)) - 2*I2L*sin(theta(2))*cos(theta(2)) - 2*m3*l2^2*sin(theta(2))*cos(theta(2))...
     + 2*m3*lc3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + 2*m3*l2*lc3*sin(theta(2))*sin(theta(2)+theta(3)) - 2*m3*l2*lc3*cos(theta(2))*cos(theta(2)+theta(3))...
     + 2*I3L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - 2*I3A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + 2*m4*(l3 - lc4)^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
     - 2*m4*l2^2*sin(theta(2))*cos(theta(2)) + 2*m4*(l3 - lc4)*l2*sin(theta(2))*sin(theta(2)+theta(3)) - 2*m4*(l3 - lc4)*l2*cos(theta(2))*cos(theta(2)+theta(3))...
     + 2*I4L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - 2*I4A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + 2*mL*l3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
     - 2*mL*l2^2*sin(theta(2))*cos(theta(2)) + 2*mL*l2*l3*sin(theta(2))*sin(theta(2)+theta(3)) - 2*mL*l2*l3*cos(theta(2))*cos(theta(2)+theta(3));
B12 =  2*m3*lc3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - 2*m3*l2*lc3*cos(theta(2))*cos(theta(2)+theta(3)) + 2*I3L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
     - 2*I3A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + 2*m4*(l3-lc4)^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - 2*m4*(l3-lc4)*l2*cos(theta(2))*cos(theta(2)+theta(3))...
     + 2*I4L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - 2*I4A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + 2*mL*l3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
     - 2*mL*l2*l3*cos(theta(2))*cos(theta(2)+theta(3));
B15 =  I4A*sin(theta(2)+theta(3));
B16 =  I4A*sin(theta(2)+theta(3));
B23 = -I4A*sin(theta(2)+theta(3));
B24 = -2*m3*l2*lc3*cos(theta(3)) - 2*mL*l2*l3*cos(theta(3));
B33 = -I4A*sin(theta(2)+theta(3));
B41 =  I4A*sin(theta(2)+theta(3));
B42 =  I4A*sin(theta(2)+theta(3));
B = [B11, B12, 0, 0, B15, B16; 0, 0, B23, B24, 0, 0; 0, 0, B33, 0, 0, 0; B41, B42, 0, 0, 0, 0];

% Centrifugal Matrix
C21 = -(-m2*(l2-lc2)^2*sin(theta(2))*cos(theta(2)) + I2A*sin(theta(2))*cos(theta(2)) - I2L*sin(theta(2))*cos(theta(2)) - m3*l2^2*sin(theta(2))*cos(theta(2))...
     + m3*lc3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + m3*l2*lc3*sin(theta(2))*sin(theta(2)+theta(3)) - m3*l2*lc3*cos(theta(2))*cos(theta(2)+theta(3))  ...
     + I3L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - I3A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + m4*(l3-lc4)^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
     - m4*l2^2*sin(theta(2))*cos(theta(2)) + m4*(l3-lc4)*l2*sin(theta(2))*sin(theta(2)+theta(3)) - m4*(l3-lc4)*l2*cos(theta(2))*cos(theta(2)+theta(3)) ...
     + I4L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - I4A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + mL*l3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
     - mL*l2^2*sin(theta(2))*cos(theta(2)) + mL*l2*l3*sin(theta(2))*sin(theta(2)+theta(3)) - mL*l2*l3*cos(theta(2))*cos(theta(2)+theta(3)));
C23 = -mL*lc3*l2*cos(theta(3)) - m4*l2*cos(theta(3))*(l3 - lc4) + mL*l2*l3*cos(theta(3));
C31 = -(m3*lc3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - m3*l2*lc3*cos(theta(2))*cos(theta(2)+theta(3)) + I3L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))...
      - I3A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) + m4*(l3-lc4)^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) ...
      - m4*(l3-lc4)*l2*cos(theta(2))*cos(theta(2)+theta(3)) + I4L*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - I4A*sin(theta(2)+theta(3))*cos(theta(2)+theta(3))... 
      + mL*l3^2*sin(theta(2)+theta(3))*cos(theta(2)+theta(3)) - mL*l2*l3*cos(theta(2))*cos(theta(2)+theta(3)));
C32 = m3*l2*lc3*cos(theta(3)) + mL*l2*l3*cos(theta(3));
C = [0, 0, 0, 0; C21, 0, C23, 0; C31, C32, 0, 0; 0, 0, 0, 0];

% Gravity Matrix

G2 = -g*(m2*(l2 - lc2)*cos(theta(2)) + m3*(l2*cos(theta(2)) - lc3*sin(theta(2)+theta(3))) + m4*(l2*cos(theta(2)) - (l3 - lc4)*sin(theta(2)+theta(3))) + mL*(l2*cos(theta(2)) - l3*sin(theta(2)+theta(3))) );
G3 = g*(m3*lc3*sin(theta(2)+theta(3)) + m4*(l3 - lc4)*sin(theta(2)+theta(3)) + mL*l3*sin(theta(2)+theta(3)) );

G = [0; G2; G3; 0];

%% Friction
% Friction = [0; 0; 0; 0];

Bv = [0.2119; 0.0457; 0.001; 0.008]; % Viscous coeffcients
Bc = [0.0838; 0.6701; 0.6156; 0.0275]; % Coulomb coeffcients

Friction = [Bv(1)*theta_d(1) + Bc(1)*sign(theta_d(1));...
             Bv(2)*theta_d(2) + Bc(2)*sign(theta_d(2));...
             Bv(3)*theta_d(3) + Bc(3)*sign(theta_d(3));...
             Bv(4)*theta_d(4) + Bc(4)*sign(theta_d(4))];  

%% Torque Computation (without Gravity)

B_signals = [theta_d(1) .* theta_d(2);...
             theta_d(1) .* theta_d(3);...
             theta_d(1) .* theta_d(4);...
             theta_d(2) .* theta_d(3);...
             theta_d(2) .* theta_d(4);...
             theta_d(3) .* theta_d(4);...
             ];

tau = M * theta_dd + B * B_signals + C * theta_d.^2 + G + Friction;
end

%%