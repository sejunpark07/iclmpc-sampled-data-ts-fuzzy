clc
clear all;
tf=100;  % final time
ti=0.1;  % runge kutta sample time 
tspan=0:ti:tf;
% Load the data for various iterations
df1 = readtable('data/H2_values.csv');
df10 = readtable('data/iteration_10_data.csv');
df_feasible = readtable('data/robot_state_history_feasible_v2.csv');
df_leader = readtable('data/robot_state_history.csv');

% Extract data for each iteration
X1 = df1.X; Y1 = df1.Y; theta1 = df1.Theta; time1 = df1.Time;
X10 = df10.X; Y10 = df10.Y; theta10 = df10.Theta;
X_l = df_leader.X; Y_l = df_leader.Y; theta_l = df_leader.Theta;
X_fea = df_feasible.X; Y_fea = df_feasible.Y; theta_fea = df_feasible.Theta;

%for i=1:1:1000
%    X_fea(i) = X_l(i);
%    Y_fea(i) = Y_l(i);
%    theta_fea(i) = 0;
%end
% Create a 3D plot
figure;
ax = axes('NextPlot','add');
view(3);

% Plot trajectories for each iteration
plot3(ax, X1, Y1, theta1, 'LineStyle', '--', 'LineWidth', 2, 'Color', 'black');
plot3(ax, X10, Y10, theta10, 'LineStyle', '-', 'LineWidth', 2, 'Color', 'blue');
plot3(ax, X_l, Y_l, theta_l, 'LineStyle', '-', 'LineWidth', 2, 'Color', 'red');
plot3(ax, X_fea, Y_fea, theta_fea, 'LineStyle', '-', 'LineWidth', 2, 'Color', 'green');
% Setting labels and title
xlabel(ax, 'X');
ylabel(ax, 'Y');
zlabel(ax, 'Theta');
legend(ax, 'H2 optimal control', 'ICLMPC', 'Feasible trajectory', 'Leader');

figure()
plot(tspan(1:1000), X_l')
hold on
plot(tspan(1:1000), Y_l')
hold on
plot(tspan(1:1000), theta_l')
legend('x','y','theta')
grid(ax, 'on');

% Make the graph tight
axis(ax, 'tight');
