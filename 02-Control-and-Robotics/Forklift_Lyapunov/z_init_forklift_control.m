%% Forklift nonlinear control initialization

%% 1. Load identified model parameters

load('forklift_config.mat', 'P');

%% 2. Load controller parameters

load('forklift_controller_parameters.mat', ...
    'ctrl_param', ...
    'kappa_bp', ...
    'delta_lut');

%% 3. Load initial vehicle pose

load('forklift_initial_pose.mat', 'pose_initial');

%% 4. Ensure correct signal dimensions

ctrl_param   = ctrl_param(:);
kappa_bp     = kappa_bp(:);
delta_lut    = delta_lut(:);
pose_initial = pose_initial(:);

%% 5. Initialize vehicle conditions

ForkliftParams.initConditions.load = 0;
ForkliftParams.initConditions.velocity = 0;
ForkliftParams.initConditions.steerAngle = 0;

ForkliftParams.initConditions.mastLiftPos = 0;
ForkliftParams.initConditions.mastTiltAngle = 0;
ForkliftParams.initConditions.carriageSideShiftPos = 0;

idleCond.load = 0;

%% 6. Load the Simulink model

load_system('sm_forklift');

%% 7. Generate the reference trajectory

run('t_generate_curved_reference.m');

%% 8. Validate controller parameters

assert(numel(ctrl_param) == 10, ...
    'Invalid controller parameter dimensions.');

assert(numel(kappa_bp) == 1401, ...
    'Invalid curvature table dimensions.');

assert(numel(delta_lut) == 1401, ...
    'Invalid steering table dimensions.');

assert(numel(pose_initial) == 3, ...
    'Invalid initial pose dimensions.');

assert(all(diff(kappa_bp) > 0), ...
    'The curvature table must be strictly increasing.');

assert(isa(ts_ref, 'timeseries'), ...
    'The reference must be a timeseries object.');

assert(size(ts_ref.Data, 2) == 6, ...
    'Invalid reference signal dimensions.');

%% 9. Configure simulation duration

stopTime = ts_ref.Time(end);

set_param('sm_forklift', ...
    'StopTime', num2str(stopTime));

%% 10. Display initialization results

fprintf('\n');
fprintf('========================================\n');
fprintf(' FORKLIFT NONLINEAR CONTROL\n');
fprintf('========================================\n');

fprintf('Controller: Lyapunov-based\n');
fprintf('Reference: Three-turn trajectory\n');
fprintf('Payload: %.0f kg\n', idleCond.load);

fprintf('\n--- Model parameters ---\n');

fprintf('Wheelbase: %.6f m\n', P.L);
fprintf('Velocity gain: %.6f\n', P.Kv);
fprintf('Maximum curvature: %.6f 1/m\n', ...
    P.kappa_max);

fprintf('\n--- Controller parameters ---\n');

fprintf('Sampling time: %.3f s\n', P.Ts);
fprintf('Longitudinal gain: %.3f\n', P.kx);
fprintf('Lateral gain: %.3f\n', P.ky);
fprintf('Heading gain: %.3f\n', P.kphi);

fprintf('\n--- Reference trajectory ---\n');

fprintf('Maximum reference speed: %.3f m/s\n', ...
    max(ts_ref.Data(:,4)));

fprintf('Simulation duration: %.1f s\n', ...
    stopTime);

fprintf('\nInitialization: PASS\n');
fprintf('Model ready for simulation.\n');

fprintf('========================================\n');