%% ============================================================
% Z-AXIS: POSITION + VELOCITY + ACCELERATION
% ============================================================

clc;
close all;


%% ============================================================
% CHECK DATA
% ============================================================

if ~exist('Z_position','var')
    error('Variable "Z_position" does not exist in Workspace.');
end

if ~exist('Z_Velocity','var')
    error('Variable "Z_Velocity" does not exist in Workspace.');
end

if ~exist('Z_Acceleration','var')
    error('Variable "Z_Acceleration" does not exist in Workspace.');
end


%% ============================================================
% GET DATA
% ============================================================

% ------------------------------------------------------------
% Position
% ------------------------------------------------------------

t_pos = Z_position.Time;
pos_data = Z_position.Data;

z_actual = pos_data(:,1);
z_ref    = pos_data(:,2);


% ------------------------------------------------------------
% Velocity
% ------------------------------------------------------------

t_vel = Z_Velocity.Time;
vel_data = Z_Velocity.Data;

vz_actual = vel_data(:,1);


% ------------------------------------------------------------
% Acceleration
% ------------------------------------------------------------

t_acc = Z_Acceleration.Time;
acc_data = Z_Acceleration.Data;

az_actual = acc_data(:,1);


%% ============================================================
% CALCULATE PERFORMANCE VALUES
% ============================================================

% ------------------------------------------------------------
% Position Error
% ------------------------------------------------------------

position_error = z_actual - z_ref;

% Maximum absolute position error
max_position_error = max(abs(position_error));

% Final position error
final_position_error = position_error(end);


% ------------------------------------------------------------
% Maximum Velocity Magnitude
% ------------------------------------------------------------

max_velocity = max(abs(vz_actual));


% ------------------------------------------------------------
% Maximum Acceleration Magnitude
% ------------------------------------------------------------

max_acceleration = max(abs(az_actual));


%% ============================================================
% CREATE FIGURE
% ============================================================

fig = figure( ...
    'Name','Z-axis Motion Analysis', ...
    'Color','white', ...
    'Units','centimeters', ...
    'Position',[2 2 18 23]);

tl = tiledlayout(fig,3,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');


%% ============================================================
% 1. POSITION
% ============================================================

ax1 = nexttile;

plot(t_pos,z_actual, ...
    'LineWidth',1.5, ...
    'LineStyle','-');

hold on;

plot(t_pos,z_ref, ...
    'LineWidth',1.5, ...
    'LineStyle','--');

grid on;
box on;

ylabel('Position (m)');
title('Z-axis Position','Color','black');

lgd1 = legend( ...
    'Actual Position', ...
    'Desired Position', ...
    'Location','best');

lgd1.Color     = 'white';
lgd1.TextColor = 'black';
lgd1.EdgeColor = 'black';

set(gca, ...
    'Color','white', ...
    'XColor','black', ...
    'YColor','black', ...
    'GridColor',[0 0 0], ...
    'FontSize',11);


%% ============================================================
% 2. VELOCITY
% ============================================================

ax2 = nexttile;

plot(t_vel,vz_actual, ...
    'LineWidth',1.5);

grid on;
box on;

ylabel('Velocity (m/s)');
title('Z-axis Velocity','Color','black');

lgd2 = legend( ...
    'Velocity', ...
    'Location','best');

lgd2.Color     = 'white';
lgd2.TextColor = 'black';
lgd2.EdgeColor = 'black';

set(gca, ...
    'Color','white', ...
    'XColor','black', ...
    'YColor','black', ...
    'GridColor',[0 0 0], ...
    'FontSize',11);


%% ============================================================
% 3. ACCELERATION
% ============================================================

ax3 = nexttile;

plot(t_acc,az_actual, ...
    'LineWidth',1.5);

grid on;
box on;

xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
title('Z-axis Acceleration','Color','black');

lgd3 = legend( ...
    'Acceleration', ...
    'Location','best');

lgd3.Color     = 'white';
lgd3.TextColor = 'black';
lgd3.EdgeColor = 'black';

set(gca, ...
    'Color','white', ...
    'XColor','black', ...
    'YColor','black', ...
    'GridColor',[0 0 0], ...
    'FontSize',11);


%% ============================================================
% SAME X LIMIT
% ============================================================

linkaxes([ax1 ax2 ax3],'x');

xlim(ax1,[0 max(t_pos)]);


%% ============================================================
% VERTICAL LINES BASED ON ACTUAL Z POSITION
% ============================================================

% Calculate Z-axis motion from actual position
dz_actual = gradient(z_actual,t_pos);

% Threshold used to detect actual motion
threshold = 0.05;     % m/s

isMoving = abs(dz_actual) > threshold;


%% ------------------------------------------------------------
% Detect start/end of movement
% ------------------------------------------------------------

changeSignal = diff([false; isMoving; false]);

startIdx = find(changeSignal == 1);
endIdx   = find(changeSignal == -1) - 1;

startTimes = t_pos(startIdx);
endTimes   = t_pos(endIdx);

allTransitionTimes = sort([startTimes; endTimes]);


%% ------------------------------------------------------------
% Remove vertical lines that are too close together
% ------------------------------------------------------------

minLineGap = 0.5;     % s

filteredTimes = [];

for i = 1:length(allTransitionTimes)

    if isempty(filteredTimes)

        filteredTimes = allTransitionTimes(i);

    elseif allTransitionTimes(i) - filteredTimes(end) >= minLineGap

        filteredTimes(end+1,1) = allTransitionTimes(i);

    end

end


%% ------------------------------------------------------------
% Draw continuous RED vertical lines
% ------------------------------------------------------------

drawnow;

topPosition    = ax1.Position;
bottomPosition = ax3.Position;

y_bottom = bottomPosition(2);
y_top    = topPosition(2) + topPosition(4);

xLimits = ax1.XLim;

for i = 1:length(filteredTimes)

    t_transition = filteredTimes(i);

    % Convert simulation time to normalized figure coordinate
    xNormalized = topPosition(1) + ...
        (t_transition - xLimits(1)) / ...
        (xLimits(2) - xLimits(1)) * ...
        topPosition(3);

    annotation(fig,'line', ...
        [xNormalized xNormalized], ...
        [y_bottom y_top], ...
        'Color','r', ...
        'LineStyle','--', ...
        'LineWidth',1.5);

end


%% ============================================================
% DISPLAY RESULTS IN COMMAND WINDOW
% ============================================================

disp('==============================================');
disp('Z-AXIS MOTION ANALYSIS');
disp('==============================================');

fprintf('Maximum position error = %.4f m\n', ...
    max_position_error);

fprintf('Final position error   = %.4f m\n', ...
    final_position_error);

fprintf('Maximum velocity       = %.4f m/s\n', ...
    max_velocity);

fprintf('Maximum acceleration   = %.4f m/s^2\n', ...
    max_acceleration);

disp('==============================================');