%% ============================================================
% PACKAGE POSITION ERROR - X AND Y
% ============================================================

clc;
close all;


%% ============================================================
% CHECK DATA
% ============================================================

if ~exist('Package_X','var')
    error('Variable "Package_X" does not exist in Workspace.');
end

if ~exist('Package_Y','var')
    error('Variable "Package_Y" does not exist in Workspace.');
end


%% ============================================================
% GET DATA
% ============================================================

% X-axis error
t_x = Package_X.Time;
error_x = Package_X.Data;

% Y-axis error
t_y = Package_Y.Time;
error_y = Package_Y.Data;


%% ============================================================
% FINAL VALUES
% ============================================================

final_error_x = error_x(end);
final_error_y = error_y(end);


%% ============================================================
% CREATE FIGURE
% ============================================================

figure( ...
    'Name','Package Position Error', ...
    'Color','white');


%% ------------------------------------------------------------
% X-axis package error
% ------------------------------------------------------------

subplot(2,1,1);

plot(t_x,error_x, ...
    'LineWidth',1.5);

grid on;
box on;

ylabel('Error X (m)');
title('Package Position Error along X-axis', ...
      'Color','black');

set(gca, ...
    'Color','white', ...
    'XColor','black', ...
    'YColor','black', ...
    'GridColor',[0 0 0], ...
    'FontSize',11);


%% ------------------------------------------------------------
% Y-axis package error
% ------------------------------------------------------------

subplot(2,1,2);

plot(t_y,error_y, ...
    'LineWidth',1.5);

grid on;
box on;

xlabel('Time (s)');
ylabel('Error Y (m)');
title('Package Position Error along Y-axis', ...
      'Color','black');

set(gca, ...
    'Color','white', ...
    'XColor','black', ...
    'YColor','black', ...
    'GridColor',[0 0 0], ...
    'FontSize',11);


%% ============================================================
% DISPLAY FINAL VALUES
% ============================================================

disp('==============================================');
disp('PACKAGE FINAL POSITION ERROR');
disp('==============================================');

fprintf('Final X error = %.4f m\n', final_error_x);
fprintf('Final Y error = %.4f m\n', final_error_y);

disp('==============================================');