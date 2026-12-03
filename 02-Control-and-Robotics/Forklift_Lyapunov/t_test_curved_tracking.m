% clc;
% close all;
%% 1. Load parameters

load('forklift_config.mat','P');

D = load('forklift_curved_reference.mat');

%% 2. Read simulation outputs

ts_pose  = out.get('pose_meas');
ts_r     = out.get('ref_meas');
ts_V     = out.get('lyapunov_V');

ts_vcmd  = out.get('v_cmd_test');
ts_delta = out.get('delta_cmd_test');

%% 3. Evaluation time

Ts = P.Ts;

T_end = min([
    ts_pose.Time(end)
    ts_r.Time(end)
    ts_V.Time(end)
    ts_vcmd.Time(end)
    ts_delta.Time(end)
]);

assert(T_end >= 89.9, ...
    'Simulation stopped too early.');

t = (0:Ts:T_end)';

%% 4. Resample signals

pose = read_signal(ts_pose,t,3,'linear');

ref = read_signal(ts_r,t,6,'previous');

V_ctrl = read_signal(ts_V,t,1,'previous');

v_cmd = read_signal(ts_vcmd,t,1,'previous');

delta_cmd = read_signal( ...
    ts_delta,t,1,'previous');

%% 5. Actual vehicle pose

x = pose(:,1);
y = pose(:,2);

phi = unwrap(pose(:,3));

%% 6. Reference trajectory

xr = ref(:,1);
yr = ref(:,2);

phir = ref(:,3);

vr = ref(:,4);
wr = ref(:,5);

enable = ref(:,6);

%% 7. Tracking errors

dx = xr-x;
dy = yr-y;

ex = cos(phi).*dx + sin(phi).*dy;

ey = -sin(phi).*dx + cos(phi).*dy;

ephi = atan2( ...
    sin(phir-phi), ...
    cos(phir-phi));

e_pos = hypot(dx,dy);

%% 8. Actual velocity and yaw rate

vx = gradient(x,t);
vy = gradient(y,t);

v_actual = cos(phi).*vx ...
    + sin(phi).*vy;

v_lat = -sin(phi).*vx ...
    + cos(phi).*vy;

omega_actual = gradient(phi,t);

%% 9. Actual Lyapunov function

V_actual = 0.5*(ex.^2+ey.^2) ...
    +(1-cos(ephi))/P.ky;

%% 10. Evaluation intervals

idx_active = enable >= 0.5;

idx_first = find(idx_active,1,'first');

idx_final = t >= T_end-5;

assert(~isempty(idx_first), ...
    'Controller was not activated.');

%% 11. Global performance

RMSE_x = sqrt(mean(ex(idx_active).^2));

RMSE_y = sqrt(mean(ey(idx_active).^2));

RMSE_phi = rad2deg( ...
    sqrt(mean(ephi(idx_active).^2)));

RMSE_pos = sqrt( ...
    mean(e_pos(idx_active).^2));

RMSE_v = sqrt(mean( ...
    (vr(idx_active)-v_actual(idx_active)).^2));

RMSE_w = sqrt(mean( ...
    (wr(idx_active)-omega_actual(idx_active)).^2));

max_pos = max(e_pos(idx_active));

max_lateral = max(abs(ey(idx_active)));

max_heading = rad2deg( ...
    max(abs(ephi(idx_active))));

final_error = e_pos(end);

SSE_pos = mean(e_pos(idx_final));

%% 12. Actuator performance

acc_cmd = diff(v_cmd)/Ts;

delta_rate = diff(delta_cmd)/Ts;

v_peak = max(abs(v_cmd));

delta_peak = max(abs(delta_cmd));

acc_peak = max(abs(acc_cmd));

delta_rate_peak = max(abs(delta_rate));

%% 13. Saturation analysis

idx_moving = idx_active & vr > 0.05;

velocity_sat = ...
    abs(v_cmd) >= P.v_cmd_design_max-1e-6;

steering_sat = ...
    abs(delta_cmd) >= P.delta_cmd_max-1e-6;

rate_sat = ...
    abs(delta_rate) >= P.delta_rate_design-1e-6;

velocity_sat_percent = ...
    100*mean(velocity_sat(idx_moving));

steering_sat_percent = ...
    100*mean(steering_sat(idx_moving));

rate_sat_percent = ...
    100*mean(rate_sat(idx_moving(2:end)));

%% 14. Lyapunov performance

V_initial = V_actual(idx_first);

V_final = V_actual(end);

V_reduction = 100*(1-V_final/V_initial);

%% 15. Display global results

fprintf('=== CURVED TRAJECTORY TRACKING ===\n\n');

fprintf('Initial position error = %.6f m\n', ...
    e_pos(idx_first));

fprintf('Final position error = %.6f m\n', ...
    final_error);

fprintf('Position RMSE = %.6f m\n', ...
    RMSE_pos);

fprintf('Longitudinal RMSE = %.6f m\n', ...
    RMSE_x);

fprintf('Lateral RMSE = %.6f m\n', ...
    RMSE_y);

fprintf('Heading RMSE = %.6f deg\n', ...
    RMSE_phi);

fprintf('Velocity RMSE = %.6f m/s\n', ...
    RMSE_v);

fprintf('Yaw rate RMSE = %.6f rad/s\n', ...
    RMSE_w);

fprintf('Maximum position error = %.6f m\n', ...
    max_pos);

fprintf('Maximum lateral error = %.6f m\n', ...
    max_lateral);

fprintf('Maximum heading error = %.6f deg\n', ...
    max_heading);

fprintf('Final interval mean position error = %.6f m\n', ...
    SSE_pos);

fprintf('Final longitudinal error = %.6f m\n', ...
    ex(end));

fprintf('Final lateral error = %.6f m\n', ...
    ey(end));

fprintf('Final heading error = %.6f deg\n', ...
    rad2deg(ephi(end)));

%% 16. Individual turn performance

fprintf('\n=== INDIVIDUAL TURN PERFORMANCE ===\n');

turns = D.turns;

turn_results = zeros(3,5);

for i = 1:size(turns,1)

    idx = t >= turns(i,1) ...
        & t <= turns(i,2);

    turn_results(i,1) = i;

    turn_results(i,2) = ...
        sqrt(mean(e_pos(idx).^2));

    turn_results(i,3) = ...
        sqrt(mean(ey(idx).^2));

    turn_results(i,4) = ...
        rad2deg(sqrt(mean(ephi(idx).^2)));

    turn_results(i,5) = ...
        max(e_pos(idx));

end

TurnTable = array2table( ...
    turn_results, ...
    'VariableNames', {
    'Turn'
    'Position_RMSE_m'
    'Lateral_RMSE_m'
    'Heading_RMSE_deg'
    'Max_position_error_m'});

disp(TurnTable);

%% 17. Actuator results

fprintf('\n=== ACTUATOR PERFORMANCE ===\n');

fprintf('Maximum velocity command = %.6f m/s\n', ...
    v_peak);

fprintf('Maximum steering command = %.6f deg\n', ...
    delta_peak);

fprintf('Maximum command acceleration = %.6f m/s^2\n', ...
    acc_peak);

fprintf('Maximum steering rate = %.6f deg/s\n', ...
    delta_rate_peak);

fprintf('Velocity saturation = %.4f %%\n', ...
    velocity_sat_percent);

fprintf('Steering saturation = %.4f %%\n', ...
    steering_sat_percent);

fprintf('Steering rate saturation = %.4f %%\n', ...
    rate_sat_percent);

%% 18. Lyapunov results

fprintf('\n=== LYAPUNOV FUNCTION ===\n');

fprintf('Initial V = %.10f\n',V_initial);

fprintf('Final V = %.10f\n',V_final);

fprintf('V reduction = %.6f %%\n', ...
    V_reduction);

%% 19. Validation

fprintf('\n=== VALIDATION ===\n');

check_result(RMSE_pos <= 0.05, ...
    'Position RMSE');

check_result(RMSE_y <= 0.03, ...
    'Lateral RMSE');

check_result(RMSE_phi <= 2, ...
    'Heading RMSE');

check_result(final_error <= 0.02, ...
    'Final position error');

check_result(v_peak <= ...
    P.v_cmd_design_max+1e-6, ...
    'Velocity constraint');

check_result(delta_peak <= ...
    P.delta_cmd_max+1e-6, ...
    'Steering constraint');

check_result(acc_peak <= ...
    P.a_design+1e-5, ...
    'Acceleration constraint');

check_result(delta_rate_peak <= ...
    P.delta_rate_design+1e-5, ...
    'Steering rate constraint');

check_result(V_final<V_initial, ...
    'Lyapunov function reduction');

%% 20. XY trajectory

figure('Color','w');

plot(xr,yr,'k--','LineWidth',1.8);
hold on;

plot(x,y,'b','LineWidth',1.5);

plot(x(1),y(1),'go', ...
    'MarkerFaceColor','g');

plot(x(end),y(end),'ro', ...
    'MarkerFaceColor','r');

grid on;
axis equal;

xlabel('X (m)');
ylabel('Y (m)');

legend('Reference','Actual', ...
    'Initial position','Final position', ...
    'Location','best');

title('Closed-loop curved trajectory tracking');

%% 21. Pose tracking

figure('Color','w');

subplot(3,1,1);

plot(t,xr,'k--','LineWidth',1.5);
hold on;
plot(t,x,'b','LineWidth',1.3);

grid on;
ylabel('X (m)');
legend('Reference','Actual');

subplot(3,1,2);

plot(t,yr,'k--','LineWidth',1.5);
hold on;
plot(t,y,'b','LineWidth',1.3);

grid on;
ylabel('Y (m)');

subplot(3,1,3);

plot(t,rad2deg(phir), ...
    'k--','LineWidth',1.5);

hold on;

plot(t,rad2deg(phi), ...
    'b','LineWidth',1.3);

grid on;
ylabel('Heading (deg)');
xlabel('Time (s)');

sgtitle('Vehicle pose tracking');

%% 22. Body-frame errors

figure('Color','w');

subplot(3,1,1);

plot(t,ex,'b','LineWidth',1.5);
grid on;
ylabel('e_x (m)');

subplot(3,1,2);

plot(t,ey,'b','LineWidth',1.5);
grid on;
ylabel('e_y (m)');

subplot(3,1,3);

plot(t,rad2deg(ephi), ...
    'b','LineWidth',1.5);

grid on;
ylabel('e_\phi (deg)');
xlabel('Time (s)');

sgtitle('Body-frame tracking errors');

%% 23. Control signals

figure('Color','w');

subplot(4,1,1);

plot(t,vr,'k--','LineWidth',1.5);
hold on;
plot(t,v_actual,'b','LineWidth',1.3);

grid on;
ylabel('v (m/s)');
legend('Reference','Actual');

subplot(4,1,2);

plot(t,wr,'k--','LineWidth',1.5);
hold on;
plot(t,omega_actual,'b','LineWidth',1.3);

grid on;
ylabel('\omega (rad/s)');

subplot(4,1,3);

plot(t,v_cmd,'b','LineWidth',1.3);
hold on;

yline(P.v_cmd_design_max,'r--');

grid on;
ylabel('v_{cmd} (m/s)');

subplot(4,1,4);

plot(t,delta_cmd,'b','LineWidth',1.3);
hold on;

yline(P.delta_cmd_max,'r--');
yline(-P.delta_cmd_max,'r--');

grid on;
ylabel('\delta_{cmd} (deg)');
xlabel('Time (s)');

sgtitle('Control signals');

%% 24. Lyapunov function

figure('Color','w');

plot(t,V_actual,'b','LineWidth',1.5);
hold on;

plot(t,V_ctrl,'r--','LineWidth',1.3);

grid on;

xlabel('Time (s)');
ylabel('V(t)');

legend('Actual pose', ...
       'Controller feedback');

title('Lyapunov function evolution');

%% 25. Position error

figure('Color','w');

plot(t,e_pos,'b','LineWidth',1.5);
hold on;

yline(0.05,'r--','5 cm');

for i = 1:3

    xline(turns(i,1),'k:');
    xline(turns(i,2),'k:');

end

grid on;

xlabel('Time (s)');
ylabel('Position error (m)');

title('Position tracking error');

%% 26. Save results

save('forklift_closed_loop_curved.mat', ...
    't','x','y','phi', ...
    'xr','yr','phir','vr','wr', ...
    'ex','ey','ephi','e_pos', ...
    'v_cmd','delta_cmd', ...
    'v_actual','omega_actual','v_lat', ...
    'V_actual','V_ctrl', ...
    'RMSE_x','RMSE_y','RMSE_phi', ...
    'RMSE_pos','RMSE_v','RMSE_w', ...
    'final_error','SSE_pos', ...
    'max_pos','max_lateral','max_heading', ...
    'V_initial','V_final','V_reduction', ...
    'turn_results','TurnTable', ...
    'velocity_sat_percent', ...
    'steering_sat_percent', ...
    'rate_sat_percent');

writetable(TurnTable, ...
    'forklift_turn_performance.csv');

%% Local function: read timeseries

function data = read_signal(ts,t,n,method)

    tr = ts.Time(:);

    nr = numel(tr);

    raw = zeros(nr,n);

    for k = 1:nr

        s = getsamples(ts,k);

        raw(k,:) = reshape(s.Data,1,n);

    end

    [tr,idx] = unique(tr,'last');

    raw = raw(idx,:);

    data = interp1( ...
        tr,raw,t,method,'extrap');

end

%% Local function: validation

function check_result(condition,name)

    if condition

        fprintf('%s: PASS\n',name);

    else

        fprintf('%s: FAIL\n',name);

    end

end