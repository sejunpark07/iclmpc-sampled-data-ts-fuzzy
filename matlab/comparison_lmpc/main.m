%% LMPC, Continuous plant & Piecewise control input
% Sampled-data LMPC
% 2021.09.25
clc
clear all
close all
% addpath('utils','-end')
global wr
wr = 0.1;
%% Options
LMPC_options.solver  = 'sedumi'; % Options are 'gurobi' or 'quadprog'. IMPORTANT: Use gurobi for better precision;
LMPC_options.norm    = 2;        % Options 1-norm or 2-norm;
LMPC_options.goalSet = 0;        % Options 0 => xf = origin, 1 xf = set around origin;

%% Define your system 
[U, X, Q, R] = DefineSystem();

% Set controller horizon, Rungekutta sampling, Sampling interval
N = 5;
ti = 0.01;
h = 0.1;
% Compute Goal Set
invariantGoalSet = [];

%% Load the first feasible solution
load('feasibleSolution.mat')
% Plot the feasible solution
% figure
% plot(x_feasible(1,:),x_feasible(2,:),'-o')
% h = legend('First Feasible Solution','interpreter','latex');
% xlabel('$$x_1$$','interpreter','latex','fontsize',20);
% ylabel('$$x_2$$','interpreter','latex','fontsize',20);
% set(h,'fontsize',15);
%% =================================================================
%  ======================= Now Run Learning MPC ===========================
%  ========================================================================
%% Initialize Safe Set and Q-funtion
x_cl{1} = x_feasible;                          % Safe set vector: Vector collecting the state of the performed iterations
u_cl{1} = u_feasible;                         % Safe Input set vector: Vector collecting the input of the performed iterations
Qfun = ComputeCost(x_feasible, u_feasible, Q, R); % Q-function vector: Vector collecting the cost-to-go of the stored states
IterationCost{1} = Qfun;
Iterations = 10;
x0 = x_cl{1}(:,1);


%% Run the MPC
N_CFTOCP =6;
[sam_temp_x, sam_temp_u, hold_temp_x, hold_temp_u, con_x] = solve_CFTOCP(x0, N_CFTOCP, Q, R, X, U,ti,h);

optCost = ComputeCost(hold_temp_x, hold_temp_u, Q, R); % Q-function vector: Vector collecting the cost-to-go of the store states
optCost(1)
size(sam_temp_x,2)
size(sam_temp_u,2)

%% Now run the LMPC
[x_LMPC, u_LMPC, x_cl, u_cl, IterationCost, SS,it_time] = LMPC(x0, x_cl, u_cl, IterationCost, Q, R, N, Iterations, X, U, LMPC_options,ti,h);

%% Plot General MPC
% sim_period = ti;
% sim_time = (N_CFTOCP*(h/ti)*ti);
% t = 0:sim_period:sim_time;
% sample_size = size(t, 2);

% plot LMPC
sim_period = ti;
sim_time = size(x_LMPC,2)*ti;
t = 0:sim_period:sim_time-ti;
sample_size = size(t, 2);

% Ext_u_LMPC = u_LMPC;
% for i=1:size(u_opt,2)-size(u_LMPC,2)
%     Ext_u_LMPC(:,size(u_LMPC,2)+i)=u_LMPC(:,size(u_LMPC,2))
% end

% Ext_u_MPC = u_opt;
% for i=1:size(u_opt,2)-size(u_LMPC,2)
%     Ext_u_LMPC(:,size(u_LMPC,2)+i)=u_LMPC(:,size(u_LMPC,2))
% end

figure()
plot(t,x_LMPC(1,1:sample_size),'r','LineWidth',1.5)
hold on
plot(t,x_LMPC(2,1:sample_size),'b:','LineWidth',1.5)
hold on
plot(t,x_LMPC(3,1:sample_size),'k-','LineWidth',1.5)
grid on
ylabel('$x(t)$','interpreter','latex','fontsize',15)
xlabel('Time(sec)','fontsize',15)
% axis([0 sim_time -11 3])
% legend('$x_{1}(t)$','$x_{2}(t)$','$x_{3}(t)$','interpreter','latex','fontsize',15)

% figure()
% plot(t,x_opt(1,1:sample_size),'r','LineWidth',1.5)
% hold on
% plot(t,x_opt(2,1:sample_size),'b:','LineWidth',1.5)
% grid on
% ylabel('$x(t)$','interpreter','latex','fontsize',15)
% xlabel('Time(sec)','fontsize',15)
% legend('$x_{1}(t)$','$x_{2}(t)$','interpreter','latex','fontsize',15)

% figure()
% plot(t(1:size(u_LMPC,2)),u_LMPC(1,:),'-b','LineWidth',1.5)
% % plot(t,Ext_u_LMPC(1,1:sample_size),'-b','LineWidth',1.5)
% hold on
% plot(t,u_opt(1,1:sample_size),'r:','LineWidth',1.5)
% grid on
% ylabel('$u(t)$','interpreter','latex','fontsize',15)
% xlabel('Time(sec)','fontsize',15)
% legend('SDLMPC','Optimal solution','interpreter','latex','fontsize',15)
% % axis([0 5 -1.1 0.3])

figure()
plot(con_x(1,:),con_x(2,:),'r','LineWidth',1.5)
grid on
ylabel('$x_{2}(t)$','interpreter','latex','fontsize',15)
xlabel('$x_{1}(t)$','interpreter','latex','fontsize',15)
% legend('$x(t)$','interpreter','latex','fontsize',15)

%% Display Cost and Plot the Results
clc
SS = [];
for i = 1:(Iterations+1)
    SS = [SS, x_cl{i}];
    fprintf('Iteration cost at iteration %d:  %13.4f\n', [i, IterationCost{i}(1)]);
end
fprintf('Optimal Cost:  %13.4f\n', [optCost(1)]);

%%
figure()
hold on
% a  = plot(SS(1,:), SS(2,:), 'or');
aa  = plot(x_feasible(1,:), x_feasible(2,:), '-dk');
b  = plot(x_LMPC(1,:), x_LMPC(2,:), '-sb','LineWidth',1.5);
c  = plot(con_x(1,:), con_x(2,:), '--r*');
grid on
xlabel('$x_1(t)$', 'interpreter', 'latex','fontsize',15);
ylabel('$x_2(t)$', 'interpreter', 'latex','fontsize',15);
legend_val1 = string(N_CFTOCP);
% str1 = "SDLMPC ($N=5, j=4$)" + " ($N$="+ eval(legend_val1) + ", $j=$" + eval( )+")";
str = "Optimal solution" + " ($N$="+ eval(legend_val1) + ")";
h1 = legend([aa, b, c], 'Feaisble trajectory ($j=0$)', 'SDLMPC ($N=5, j=4$)', str);
set(h1,'fontsize',11, 'interpreter', 'latex')
box on
%%
itCost = [];    
for i = 1:(Iterations+1)
    itCost = [itCost, IterationCost{i}(1)];
end
figure()
semilogy([1:size(itCost,2)],itCost, '-o')
hold on
semilogy([1,size(itCost,2)],[optCost(1), optCost(1)], '-o')
grid on
xlabel('Iteration', 'interpreter', 'latex','fontsize',15);
ylabel('$x_2(t)$', 'interpreter', 'latex','fontsize',15);

figure()
plot([0:size(itCost,2)-1],itCost, '-bo')
hold on
plot([0,size(itCost,2)-1],[optCost(1), optCost(1)], '-ro')
grid on
xlabel('Iteration','fontsize',15);
ylabel('Cost','fontsize',15);
% legend('SDLMPC','Optimal solution','interpreter','latex','fontsize',15)
% xticks([0 1 2 3 4 5])
% axis([01 Iterations 0 25])

% figure()
% T = J*ti;
% tgrid2 = linspace(0,T,size(u_cl,2));
% stairs(tgrid2, [u_cl nan], '-b.');

% %%
% start = Iterations+1;
% figure()
% hold on
% for i = start:(Iterations+1)
%     a = plot(u_cl{i}, '-ob');
% end
% b = plot(u_opt, '-*k');
% h = legend([a, b], 'Input', 'Optimal Input');
% set(h,'fontsize',15, 'interpreter', 'latex')
% 
% fprintf('Converged cost:  %13.4f\n', itCost(end));
% fprintf('Optimal cost:  %13.4f\n', optCost(1));
it_time
%% DATA SAVE
time = datestr(now, 'yyyy_mm_dd');
save(['LNMPC_N=',num2str(N),'h=',num2str(h),'_Iter=',num2str(Iterations),'_Date_',num2str(time),'_3.mat'])

%% 
% plotComparisonClosedLoop(2)
