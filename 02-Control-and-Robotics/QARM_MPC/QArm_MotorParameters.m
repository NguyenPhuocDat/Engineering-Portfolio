function [tau_stall, omega_max] = QArm_MotorParameters()
%#codegen
% Stall torque (N.m)
tau_stall = [10.6;
             21.2;
             10.6;
              4.1];
% No-load angular velocity (rad/s)
omega_max = [30;
             30;
             30;
             46] * 2*pi/60;
end