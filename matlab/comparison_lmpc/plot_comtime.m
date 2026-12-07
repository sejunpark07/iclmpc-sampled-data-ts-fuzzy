clear
clc
close all

iter= [0 1 2 3 4];
lmpc_time = [0.06 83 278 344 359];
slmpc_time = [0.06 81 110 123 125];
lmpc_cost = [4717 1748 1288 1249 1245];
slmpc_cost = [4717 1451 1340 1337 1337];

figure()
a1=plot(iter(:),lmpc_time(:),'--r*','LineWidth',1.5)
hold on 
a2 =plot(iter(:),slmpc_time(:),'-sb','LineWidth',1.5)
grid on
% xlabel('Iteration','interpreter','latex','fontsize',15)
% ylabel('Computation time (sec)','interpreter','latex','fontsize',15)
xlabel('Iteration','interpreter','latex','fontsize',15)
ylabel('Computation time (sec)','interpreter','latex','fontsize',15)
h2 = legend([a1, a2], 'LMPC', 'SDLMPC');
set(h2,'fontsize',11, 'interpreter', 'latex')
xticks([0 1 2 3 4])

figure()
b1=plot(iter(:),lmpc_cost(:),'--r*','LineWidth',1.5)
hold on 
b2 =plot(iter(:),slmpc_cost(:),'-sb','LineWidth',1.5)
grid on
xlabel('Iteration','interpreter','latex','fontsize',15)
ylabel('Cost','interpreter','latex','fontsize',15)
h3 = legend([b1, b2], 'LMPC', 'SDLMPC');
set(h3,'fontsize',11, 'interpreter', 'latex')
xticks([0 1 2 3 4])