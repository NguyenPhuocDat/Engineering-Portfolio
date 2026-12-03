function dx = QArm_StateFcn_Final(x,u)
%#codegen
%% 1. States
x = double(x(:));
u = double(u(:));
q  = x(1:4);
dq = x(5:8);
%% 2. Motor parameters
[tau_stall,omega_max] = QArm_MotorParameters();
%% 3. Gravity gains
Kg = [1;
      0.2259;
      0.2121;
      1];
%% 4. Nonlinear dynamics
[h_raw,F_raw,M] = f_QArm_Dynamics_MPC( ...
    0,q,dq,zeros(4,1));
G = f_QArm_Dynamics_MPC( ...
    0,q,zeros(4,1),zeros(4,1));
%% 5. Smooth friction
Bv = [0.2119;
      0.0457;
      0.001;
      0.008];
Bc = [0.0838;
      0.6701;
      0.6156;
      0.0275];
epsilon = 0.02;
F_smooth = Bv .* dq ...
         + Bc .* tanh(dq./epsilon);
%% 6. Calibrated dynamics
h = h_raw - F_raw - G ...
    + Kg.*G + F_smooth;
%% 7. Motor torque
tau = tau_stall .* ...
      (u - dq./omega_max);
%% 8. Unconstrained acceleration
b = tau-h;
ddq_free = M\b;
ddq = ddq_free;
%% 9. Velocity limitation
vmax = pi/2;
delta_v = 0.01;
K_recovery = 100;
for j = 1:2
    if ddq(j) > 0
        scale = (vmax-dq(j))/delta_v;
        scale = min(1,max(0,scale));
        ddq(j) = scale*ddq(j);
    elseif ddq(j) < 0
        scale = (vmax+dq(j))/delta_v;
        scale = min(1,max(0,scale));
        ddq(j) = scale*ddq(j);
    end
    if dq(j) > vmax
        ddq(j) = ddq(j) ...
               - K_recovery*(dq(j)-vmax);
    elseif dq(j) < -vmax
        ddq(j) = ddq(j) ...
               - K_recovery*(dq(j)+vmax);
    end
end
%% 10. Consistent dynamic coupling
ddq(3) = (b(3) - M(3,2)*ddq(2)) ...
         / M(3,3);
ddq(4) = (b(4) - M(4,1)*ddq(1)) ...
         / M(4,4);
%% 11. State derivatives
dx = [dq;ddq];
end