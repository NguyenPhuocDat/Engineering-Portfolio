function x_next = QArm_DiscreteModel(x,u,Nsub)
%#codegen
%% Sampling time
Ts = 0.02;
h = Ts/Nsub;
%% Initial state
x_next = double(x(:));
u = double(u(:));
%% RK4 integration
for k = 1:Nsub
    k1 = QArm_StateFcn_Final( ...
        x_next,u);
    k2 = QArm_StateFcn_Final( ...
        x_next + 0.5*h*k1,u);
    k3 = QArm_StateFcn_Final( ...
        x_next + 0.5*h*k2,u);
    k4 = QArm_StateFcn_Final( ...
        x_next + h*k3,u);
    x_next = x_next + ...
        (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end
end