%% WMR, Polytopic LPV model (r=2^3), Sampled-data control
% 2021.11.24
clear
clc
close all
%% model 
r = 1;
global wr
a=2; % zero equality parameter
x0=[0 0 0]';  
wr = 0.1;
vr1 = 0.1;
vr2 = 0.2;

A{1} = [0 wr 0;
    -wr 0 vr1;
    0 0 0];
A{2} = [0 wr 0;
    -wr 0 vr2;
    0 0 0];


B= [-1 0;
    0 0;
    0 -1];
 
%% Sampling Information
hmin = 0.01;
hmax = 0.1; % maximum sampling period of controller  
xbar = 1;
%% dimension
bn=size(B,2);
n = size(A{1},1);
Zn = zeros(n);
In = eye(n);
k=3;
r=1;

%% Auxiliary Variables
e1 = [In Zn Zn]; % x(t)
e2 = [Zn In Zn]; % x(tk)
e3 = [Zn Zn In]; % dot_x(t) 

P=sdpvar(n,n,'symmetric');
R = sdpvar(n,n,'symmetric');
S1 = sdpvar(n,n,'symmetric');
X = sdpvar(n,n,'symmetric');
S2 = sdpvar(n,n);
N = sdpvar(k*n,n);
gamma = sdpvar(1,1);

%% Zero equality
M = sdpvar(n,n,'symmetric');
for i=1:2^r
    H{i} = sdpvar(bn,n);  
end

for i=1:2^r
    for j=1:2^r
         system_temp =  (e1'+a*e3')*[A{i}*M, B*H{j}, -M];
         systemt{i,j} = system_temp+system_temp';       
%          LMI_system{i,2^r+j}=systemt;
    end
end
%% LMI
% t=tk, hmin
d2 = hmin;
GAM1 = e3'*P*e1 + (e3'*P*e1)' - (e1-e2)'*S1*(e1-e2) - (e1-e2)'*S2*e2 - ((e1-e2)'*S2*e2)' + N*(e1-e2) + (N*(e1-e2))';
GAM2 =  + d2*e3'*S1*(e1-e2) + (d2*e3'*S1*(e1-e2))'  + d2*e3'*S2*e2 + (d2*e3'*S2*e2)' + d2*e3'*R*e3  + d2*e2'*X*e2;
SUM_1_11 = GAM1 + (GAM2)+ systemt{1,1};
SUM_1_12 = GAM1 + (GAM2)+ systemt{1,2};
SUM_1_21 = GAM1 + (GAM2)+ systemt{2,1};
SUM_1_22 = GAM1 + (GAM2)+ systemt{2,2};

% t=tk, hmax
d2 = hmax;
GAM1 = e3'*P*e1 + (e3'*P*e1)' - (e1-e2)'*S1*(e1-e2) - (e1-e2)'*S2*e2 - ((e1-e2)'*S2*e2)' + N*(e1-e2) + (N*(e1-e2))';
GAM2 =  + d2*e3'*S1*(e1-e2) + (d2*e3'*S1*(e1-e2))'  + d2*e3'*S2*e2 + (d2*e3'*S2*e2)' + d2*e3'*R*e3  + d2*e2'*X*e2;
SUM_2_11 = GAM1 + (GAM2) + systemt{1,1};
SUM_2_12 = GAM1 + (GAM2) + systemt{1,2};
SUM_2_21 = GAM1 + (GAM2) + systemt{2,1};
SUM_2_22 = GAM1 + (GAM2) + systemt{2,2};

% t=tk+1, hmin
d1 = hmin;
GAM1 = e3'*P*e1 + (e3'*P*e1)' - (e1-e2)'*S1*(e1-e2) - (e1-e2)'*S2*e2 - ((e1-e2)'*S2*e2)' + N*(e1-e2) + (N*(e1-e2))';
GAM3 = - d1*e2'*X*e2;
SUM_3_11 = [GAM1+GAM3+systemt{1,1} d1*N;
        (d1*N)' -d1*R];
SUM_3_12 = [GAM1+GAM3+systemt{1,2} d1*N;
        (d1*N)' -d1*R];
SUM_3_21 = [GAM1+GAM3+systemt{2,1} d1*N;
        (d1*N)' -d1*R];
SUM_3_22 = [GAM1+GAM3+systemt{2,2} d1*N;
        (d1*N)' -d1*R];
     
    
% t=tk+1, hmax
d1 = hmax;
GAM1 = e3'*P*e1 + (e3'*P*e1)' - (e1-e2)'*S1*(e1-e2) - (e1-e2)'*S2*e2 - ((e1-e2)'*S2*e2)' + N*(e1-e2) + (N*(e1-e2))';
GAM3 = - d1*e2'*X*e2;
SUM_4_11 = [GAM1+GAM3+systemt{1,1} d1*N;
        (d1*N)' -d1*R];
SUM_4_12 = [GAM1+GAM3+systemt{1,2} d1*N;
        (d1*N)' -d1*R];
SUM_4_21 = [GAM1+GAM3+systemt{2,1} d1*N;
        (d1*N)' -d1*R];
SUM_4_22 = [GAM1+GAM3+systemt{2,2} d1*N;
        (d1*N)' -d1*R];
%% V2
%% t = tk;
H1 = [1 0 0];
H2 = [0 1 0];
H3 = [0 0 1];

Set_con1 = [P M'*H1';
    (M'*H1')' xbar^2]>=0;

Set_con2 = [P M'*H2';
    (M'*H2')' xbar^2]>=0;

Set_con3 = [P M'*H3';
    (M'*H3')' xbar^2]>=0;

Per_con = [gamma x0';x0 M+M'-P]>=0;

var_con1=[SUM_1_11<=0, SUM_1_12<=0, SUM_1_21<=0, SUM_1_22<=0];
var_con2=[SUM_2_11<=0, SUM_2_12<=0, SUM_2_21<=0, SUM_2_22<=0];
var_con3=[SUM_3_11<=0, SUM_3_12<=0, SUM_3_21<=0, SUM_3_22<=0];
var_con4=[SUM_4_11<=0, SUM_4_12<=0, SUM_4_21<=0, SUM_4_22<=0];

LMItotal = [P>=0, R>=0, M>=0, gamma>=0] +Per_con+var_con1 + var_con2 +  var_con3 + var_con4  + Set_con1 + Set_con2 + Set_con3;



% LMItotal = [Final_LMI3<=0, Final_LMI4<=0, P>=0, Q2>=0, R2>=0, M>=0, Omega1>=0, con1_1>=0, con1_2>=0] + var_con1 + var_con2;

% LMItotal = [Final_LMI<=0, Final_LMI2<=0, LMI2>=0, P>=0, Q1>=0, Q2>=0, M>=0, Omega>=0] + var_con1 + var_con2;
% LMItotal = [Final_LMI+addcon1<=0, P1>=0, P2>=0, R1>=0, PSI>=0] + var_con1 + var_con2;
ops=sdpsettings('solver','sedumi','showprogress',0,'verbose',0);
solvesdp(LMItotal,gamma,ops)
sol = checkset(LMItotal)

M=double(M);
for i = 1:2^r
H{i} = double(H{i});
K{i} = H{i}*inv(M);
end
inM=inv(M);
K{1}
K{2}
lP = inM'*double(P)*inM;
lR = inM'*double(R)*inM;
lS1 = inM'*double(S1)*inM;
lS2 = inM'*double(S2)*inM;
lX = inM'*double(X)*inM;
% for i=1:2^r
% H{i}=double(H{i});
% K{i} = H{i}*inv(M);
% end
time = datestr(now, 'mm_dd');
name = ['h' num2str(hmax), 'Date', num2str(time), 'T_Sfuzzy_looped.mat'];
save(name,'K','lP','lR','lS1','lS2','lX','hmax')

%% SIMULATION
K1 = K{1};
K2 = K{2};
tf=10;  % final time
ti=0.1;  % runge kutta sample time 
tspan=0:ti:tf;
sample_size = size(tspan,2);
t = 0;
max_sampling_time_C = round(hmax/ti);
X(:,1)=x0;  % initial value
%vl = 0.05*sin(0*ti) + 0.15;
vl = 0.1;
the1 = (vr2-vl)/(vr2-vr1);
the2 = 1-the1;
K=(the1*K1+the2*K2);
U=K*X(:,1);
AA(:,1)=U;

for i=1:sample_size-1
%vl = 0.05*sin((i-1)*ti)+0.15;
vl = 0.1;
wrt = sign((i-1)*ti-5)*pi/5;
if i < sample_size/2
    angle(i) = (i-1)*ti/5;
else
    angle(i) = -(i-1)*ti/5+2;
end
if (t == max_sampling_time_C) % tk+1-tk = h
    state_tk = X(:,i);
    the1 = (vr2-vl)/(vr2-vr1);
    the2 = 1-the1;

    K=(the1*K1+the2*K2);
    U = K*state_tk;
    t = 0;
end 
AA(:,i+1)=U;
X(:,i+1)=rk6(X(:,i),U,ti,vl,wrt);
% X(1,i+1)= ti*(U(2)*X(2,i)+vl*cos(X(3,i))-U(1)) +X(1,i);
% X(2,i+1) = ti*(-U(2)*X(1,i)+vl*sin(X(3,i))) + X(2,i);
% X(3,i+1) = ti*(wr-U(2)) + X(3,i);
t = t + 1;
temp(:,i)=the1;

end
temp(:,i+1)=the1;
figure()
plot(tspan,X(1,:),'r')
hold on
plot(tspan,X(2,:),'b')
hold on
plot(tspan(1:100),angle,'k')
hold on
ylabel('x(t)')
xlabel('Time(sec)')
legend('x_{1}','x_{2}','x_{3}')
grid on

figure()
plot(tspan(1:100),angle,'r')

figure()
plot3(X(1,1:100), -X(2,1:100), angle, 'LineStyle', '-', 'LineWidth', 0.5, 'Color', 'green');
% axis([0 10 -0.6 0.1])

grid on

x_feasible = X;
u_feasible = AA(:,1:sample_size-1);
save('feasibleSolution_new.mat', 'x_feasible', 'u_feasible')




