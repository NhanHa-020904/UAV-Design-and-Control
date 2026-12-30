%% ============================================================
% SIMULATION PARAMETERS
% ============================================================

%% Time Step

Tsc = 1e-3;
Ts  = 1e-3;


%% ============================================================
% ENVIRONMENT
% ============================================================

%% Size of the ground

infPlane.x = 30;              % m
infPlane.y = 30;              % m
infPlane.z = 0.2;             % m


%% ============================================================
% PACKAGE
% ============================================================

%% Package size and density

pkgSize    = [0.2 0.2 0.15];  % m
pkgDensity = 6;               % kg/m^3


%% Package ground contact properties

pkgGrndStiff  = 10000;        % N/m
pkgGrndDamp   = 30;           % N/(m/s)
pkgGrndTransW = 1e-6;         % m


%% ============================================================
% PROPELLER
% ============================================================

%% Propeller Characteristics

propeller.diameter    = 0.254;    % m
propeller.hover_speed = 700;      % rpm


%% ============================================================
% INITIAL CONDITION
% ============================================================

%% Initial Position and Orientation of the Quadcopter

% Position
x0 = -5;                         % m
y0 = -3;                         % m
z0 = 0.06;                        % m

% Orientation (Euler Angles)
xrot = 0;                         % deg
yrot = 0;                         % deg
zrot = 0;                         % deg


%% ============================================================
% MATERIAL PROPERTY
% ============================================================

rho_nylon = 1.41;                 % g/cm^3
rho_glass = 2.56;                 % g/cm^3
rho_pla   = 1.25;                 % g/cm^3
rho_cfrp  = 6.32/3;               % g/cm^3
rho_al    = 2.66;                 % g/cm^3


%% ============================================================
% TRAJECTORY GENERATION
% ============================================================

%% ------------------------------------------------------------
% Select simulation mode
% ------------------------------------------------------------
%
% true  = Obstacle scenarios
% false = Non - Obstacle scenario
%

useObstacle = false;


%% ------------------------------------------------------------
% Original Waypoints
% ------------------------------------------------------------

x_waypt = [0 0 20 20 20]';

y_waypt = [0 20 20 0 0]';

z_waypt = [6 6 6 6 1]';

waypoints_original = [ ...
    x_waypt ...
    y_waypt ...
    z_waypt ...
    ]';


%% ============================================================
% STATIC OBSTACLES
% ============================================================

%% Obstacle dimensions
% [length width height] [m]

obsSize = [
    3   3   7;
    3   3   7;
    4   4   5
    ];


%% Obstacle position
% [x y z] = CENTER of obstacle

obsPos = [
     0   10   3.6;
    10   20   3.6;
    20   10   2.6
    ];


%% ============================================================
% APF PARAMETERS
% ============================================================

K_att = 1.0;                     % Attractive potential gain

K_rep = 2.0;                     % Repulsive potential gain

d0 = 1.5;                        % Obstacle influence distance [m]

stepSize = 0.5;                  % APF path generation step [m]

maxIterations = 200;             % Maximum APF iterations


%% ============================================================
% GENERATE TRAJECTORY WAYPOINTS
% ============================================================

if useObstacle

    %% --------------------------------------------------------
    % WITH OBSTACLES
    % --------------------------------------------------------

    waypoints = APF_path_planner( ...
        [x0; y0; z0], ...
        waypoints_original, ...
        obsPos, ...
        obsSize, ...
        K_att, ...
        K_rep, ...
        d0, ...
        stepSize, ...
        maxIterations);

    simulationMode = 'WITH OBSTACLES (APF)';

else

    %% --------------------------------------------------------
    % WITHOUT OBSTACLES
    % --------------------------------------------------------

    waypoints = waypoints_original;

    simulationMode = 'WITHOUT OBSTACLES';

end


%% ============================================================
% TIME SPOT FOR TRAJECTORY
% ============================================================

V_max = 10;                   % m/s
a_max = 1;                        % m/s^2


%% ------------------------------------------------------------
% Add initial position
% ------------------------------------------------------------

xTrajPts = [x0; waypoints(1,:)'];

yTrajPts = [y0; waypoints(2,:)'];

zTrajPts = [z0; waypoints(3,:)'];


%% ------------------------------------------------------------
% Number of trajectory segments
% ------------------------------------------------------------

numSegments = size(waypoints,2);

timespot = zeros(numSegments,1);


%% ------------------------------------------------------------
% Calculate time for each segment
% ------------------------------------------------------------

for i = 1:numSegments

    dx = xTrajPts(i+1) - xTrajPts(i);

    dy = yTrajPts(i+1) - yTrajPts(i);

    dz = zTrajPts(i+1) - zTrajPts(i);


    distance = sqrt( ...
        dx^2 + ...
        dy^2 + ...
        dz^2);


    % Time based on max velocity and acceleration
    T_velocity = (15/8) * distance / V_max;
    % v(t) = (30D/T) * (x^2 * (1-x)^2) -> v_max = (15/8) * D/T

    T_acceleration = sqrt( ...
      (10/sqrt(3)) * distance / a_max);
    % a(t) = (D/T^2) * (60x - 180x^2 + 120x^3) -> a_max = (10/sqrt(3)) *
    % (D/T^2)


    % Final segment time
    timespot(i) = max(T_velocity, T_acceleration);

end


%% ============================================================
% TARGET LOCATION
% ============================================================

targetX = waypoints(1,end);

targetY = waypoints(2,end);

targetZ = waypoints(3,end);


%% ============================================================
% QUADCOPTER POSITION CONTROLLER GAINS
% ============================================================

kp_position = 0.1;

kd_position = 2.0;


%% ============================================================
% QUADCOPTER ATTITUDE CONTROLLER GAINS
% ============================================================

kp_attitude = 10000;

ki_attitude = 0;

kd_attitude = 3600;


%% ============================================================
% QUADCOPTER ALTITUDE CONTROLLER GAINS
% ============================================================

kp_altitude = 30;

ki_altitude = 0.00275;

kd_altitude = 0.3;


%% ============================================================
% DISPLAY INFORMATION
% ============================================================

disp('==============================================')

disp(['Simulation mode: ', simulationMode])

disp('==============================================')

disp(['Number of original waypoints: ', ...
      num2str(size(waypoints_original,2))])

disp(['Number of final waypoints: ', ...
      num2str(size(waypoints,2))])

disp('==============================================')

disp(['Waypoints = ', ...
      num2str(size(waypoints,2))])

disp(['Timespot  = ', ...
      num2str(size(timespot,1))]);

disp('==============================================')

disp('Obstacle positions:')

disp(obsPos)

disp('Obstacle sizes:')

disp(obsSize)

disp('==============================================')

disp('Final trajectory waypoints:')

disp(waypoints)

disp('==============================================')


%% ============================================================
% UPDATE SIMULINK MODEL WORKSPACE
% ============================================================

modelWS = get_param('Simulation_Main','ModelWorkspace');

assignin(modelWS,'waypoints',waypoints);

assignin(modelWS,'timespot',timespot);

assignin(modelWS,'V_max',V_max);

assignin(modelWS,'kp_position',kp_position);

assignin(modelWS,'kd_position',kd_position);

assignin(modelWS,'kp_altitude',kp_altitude);

assignin(modelWS,'kd_altitude',kd_altitude);

assignin(modelWS,'ki_altitude',ki_altitude);

assignin(modelWS,'kp_attitude',kp_attitude);

assignin(modelWS,'kd_attitude',kd_attitude);

assignin(modelWS, 'ki_attitude',ki_attitude);



%% ============================================================
% OPEN SIMULINK MODEL
% ============================================================

open_system('Simulation_Main.slx');