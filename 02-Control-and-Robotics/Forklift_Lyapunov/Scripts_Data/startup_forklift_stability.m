%% Forklift project startup

% Initialize the original Simscape model
sm_forklift_params;

% Initialize the camera
Camera = sm_car_define_camera_forklift;

% Define initial test conditions
idleCond.type = 'Idle';
idleCond.load = 0; % kg

% Initialize the forklift test configuration
[activeTestCmds, simIn, stopTime, ...
    StabilitySweepInitCond, ForkliftParams] = ...
    ForkliftTestDefinitions(idleCond, ForkliftParams);

% Initialize nonlinear control and reference trajectory
run('z_init_forklift_control.m');

% Set the simulation duration
stopTime = ts_ref.Time(end);

% Open the Simulink model
open_system('sm_forklift');

% Update model stop time
set_param('sm_forklift', ...
    'StopTime', num2str(stopTime));