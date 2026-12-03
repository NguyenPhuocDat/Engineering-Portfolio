clc;
close all;

%% 1. Load parameters

load('forklift_config.mat','P');

load('forklift_controller_parameters.mat');

load('forklift_initial_pose.mat','pose_initial');

%% 2. Initial conditions

ForkliftParams.initConditions.load = 0;
idleCond.load = 0;

ForkliftParams.initConditions.velocity = 0;
ForkliftParams.initConditions.steerAngle = 0;

ForkliftParams.initConditions.mastLiftPos = 0;
ForkliftParams.initConditions.mastTiltAngle = 0;
ForkliftParams.initConditions.carriageSideShiftPos = 0;

%% 3. Simulation parameters

Ts = P.Ts;

T_stop = 90;
T_start = 1;

v_ref_max = 0.2;
a_ref = 0.2;

ex_initial = 0.05;
ey_initial = 0.05;

t = (0:Ts:T_stop)';

%% 4. Reference velocity

vr = a_ref*max(t-T_start,0);

vr = min(vr,v_ref_max);

%% 5. Smooth curvature profile

kappa_r = zeros(size(t));

% Each row: [Start time, End time, Peak curvature]

turns = [
     8   28    0.22
    33   53   -0.25
    58   78    0.22
];

for i = 1:size(turns,1)

    t1 = turns(i,1);
    t2 = turns(i,2);

    k_peak = turns(i,3);

    idx = t >= t1 & t <= t2;

    tau = (t(idx)-t1)/(t2-t1);

    kappa_r(idx) = ...
        k_peak*sin(pi*tau).^2;

end

%% 6. Reference yaw rate

omegar = vr.*kappa_r;

%% 7. Initial reference pose

x0 = pose_initial(1);
y0 = pose_initial(2);
phi0 = pose_initial(3);

xr0 = x0 ...
    + ex_initial*cos(phi0) ...
    - ey_initial*sin(phi0);

yr0 = y0 ...
    + ex_initial*sin(phi0) ...
    + ey_initial*cos(phi0);

%% 8. Integrate nonlinear kinematic model

phir = phi0 + cumtrapz(t,omegar);

xr = xr0 + cumtrapz( ...
    t,vr.*cos(phir));

yr = yr0 + cumtrapz( ...
    t,vr.*sin(phir));

%% 9. Nominal actuator commands

v_ff = vr/P.Kv;

delta_ff = interp1( ...
    P.kappa_grid, ...
    P.delta_grid, ...
    kappa_r, ...
    'linear');

acc_ff = gradient(v_ff,Ts);

delta_rate_ff = gradient(delta_ff,Ts);

%% 10. Reference feasibility

assert(max(abs(kappa_r)) <= P.kappa_max, ...
    'Reference curvature is too high.');

assert(max(v_ff) <= P.v_cmd_design_max, ...
    'Reference velocity is too high.');

assert(max(abs(acc_ff)) <= P.a_design, ...
    'Reference acceleration is too high.');

assert(max(abs(delta_ff)) <= P.delta_cmd_max, ...
    'Reference steering is too high.');

assert(max(abs(delta_rate_ff)) ...
    <= P.delta_rate_design, ...
    'Reference steering rate is too high.');

%% 11. Controller activation

enable = double(t >= T_start);

%% 12. Export reference to Simulink

ref_data = [
    xr, ...
    yr, ...
    phir, ...
    vr, ...
    omegar, ...
    enable
];

ts_ref = timeseries(ref_data,t);

%% 13. Set simulation duration

set_param('sm_forklift', ...
    'StopTime',num2str(T_stop));

%% 14. Display reference characteristics

fprintf('=== CURVED REFERENCE ===\n\n');

fprintf('Number of turns = %d\n', ...
    size(turns,1));

fprintf('Simulation duration = %.2f s\n', ...
    T_stop);

fprintf('Reference path length = %.6f m\n', ...
    trapz(t,vr));

fprintf('Maximum reference speed = %.6f m/s\n', ...
    max(vr));

fprintf('Maximum curvature = %.6f 1/m\n', ...
    max(abs(kappa_r)));

fprintf('Minimum turning radius = %.6f m\n', ...
    1/max(abs(kappa_r)));

fprintf('Maximum yaw rate = %.6f rad/s\n', ...
    max(abs(omegar)));

fprintf('Maximum nominal velocity command = %.6f m/s\n', ...
    max(v_ff));

fprintf('Maximum nominal steering command = %.6f deg\n', ...
    max(abs(delta_ff)));

fprintf('Maximum nominal steering rate = %.6f deg/s\n', ...
    max(abs(delta_rate_ff)));

fprintf('Initial position error = %.6f m\n', ...
    hypot(ex_initial,ey_initial));

fprintf('Final reference X = %.6f m\n', ...
    xr(end));

fprintf('Final reference Y = %.6f m\n', ...
    yr(end));

disp('Reference feasibility: PASS');

%% 15. Plot reference trajectory

figure('Color','w');

plot(xr,yr,'b','LineWidth',1.8);
hold on;

plot(x0,y0,'ko', ...
    'MarkerFaceColor','k');

plot(xr(1),yr(1),'go', ...
    'MarkerFaceColor','g');

plot(xr(end),yr(end),'ro', ...
    'MarkerFaceColor','r');

grid on;
axis equal;

xlabel('X (m)');
ylabel('Y (m)');

legend('Reference trajectory', ...
       'Initial vehicle position', ...
       'Reference start', ...
       'Reference end', ...
       'Location','best');

title('Reference trajectory with three turns');

%% 16. Plot reference signals

figure('Color','w');

subplot(4,1,1);

plot(t,vr,'b','LineWidth',1.5);
grid on;

ylabel('v_r (m/s)');

subplot(4,1,2);

plot(t,kappa_r,'b','LineWidth',1.5);
hold on;

yline(P.kappa_max,'r--');
yline(-P.kappa_max,'r--');

grid on;

ylabel('\kappa_r (1/m)');

subplot(4,1,3);

plot(t,rad2deg(phir), ...
    'b','LineWidth',1.5);

grid on;

ylabel('\phi_r (deg)');

subplot(4,1,4);

plot(t,omegar,'b','LineWidth',1.5);

grid on;

ylabel('\omega_r (rad/s)');
xlabel('Time (s)');

sgtitle('Reference motion characteristics');

%% 17. Plot nominal actuator commands

figure('Color','w');

subplot(2,1,1);

plot(t,delta_ff,'b','LineWidth',1.5);
hold on;

yline(P.delta_cmd_max,'r--');
yline(-P.delta_cmd_max,'r--');

grid on;

ylabel('Steering (deg)');

subplot(2,1,2);

plot(t,delta_rate_ff, ...
    'b','LineWidth',1.5);

hold on;

yline(P.delta_rate_design,'r--');
yline(-P.delta_rate_design,'r--');

grid on;

ylabel('Steering rate (deg/s)');
xlabel('Time (s)');

sgtitle('Reference actuator feasibility');

%% 18. Save reference data

save('forklift_curved_reference.mat', ...
    't','xr','yr','phir','vr','omegar', ...
    'kappa_r','delta_ff','v_ff', ...
    'turns','ts_ref', ...
    'ex_initial','ey_initial');