function [ x, uPred ] = FTOCP( x_t , N, Q, R, Qfun, SS, X, U, LMPC_options,ti,h)
% FTOCP solves the Finite Time Optimal Control Problem
% Define Yalmip Variables
global wr
import casadi.*
x1 = MX.sym('x1'); % States
x2 = MX.sym('x2');
x3 = MX.sym('x3');
x  = [x1; x2; x3];    
u1  = MX.sym('u1'); % Controls
u2  = MX.sym('u2'); % Controls
theta  = MX.sym('theta'); % Controls
u = [u1;u2;theta];

% Truck Trailer system  (nonlinear ODE)
ode = [u2*x2+theta*cos(x3)-u1; -u2*x1+theta*sin(x3); wr-u2];

f = Function('f',{x,u},{ode},{'x','u'},{'ode'});
intg_options = struct;
intg_options.tf = ti;
intg_options.simplify = true;

dae = struct;
dae.x = x;         % What are states?
dae.p = u;         % What are parameters (=fixed during the integration horizon)?

dae.ode = f(x,u);  % Expression for the right-hand side

intg = integrator('intzg','rk',dae,intg_options);
res = intg('x0',x,'p',u); % Evaluate with symbols
x_next = res.xf;
F = Function('F',{x,u},{x_next},{'x','u'},{'x_next'});

opti = casadi.Opti();

tn = N*(h/ti)+1; % ex) N=2 -> 0, 1, 2 => tn = N + 1 = 3
x = opti.variable(3,tn+1); % Decision variables for state trajetcory, tn + next_state
u = opti.variable(2,N+1);
p = opti.parameter(3,1);  % Parameter (not optimized over)
% theta1 = opti.variable(1,1); % Decision variables for state trajetcory, tn + next_state

K{1} = [2.6121   -0.7288   -0.0486
        -0.0459    1.1225    2.6765];
K{2} = [2.6121   -0.7288   -0.0486
        -0.0459    1.1225    2.6765];
lP = [5.1740   -1.6006    0.0541
   -1.6006    2.1409    2.1868
    0.0541    2.1868    5.2529];

lambda = opti.variable(length(Qfun),1);

% Select state and input constraints matrices from polyhedrons
Hx  = X.A;  bx  = X.b;
Hu  = U.A;  bu  = U.b;

%% ======= Constraints Definition ======
% Initial Condition
opti.subject_to(x(:,1)==p);
% opti.subject_to(x(:,tn+1)'*lP*x(:,tn+1) <= 1);
opti.subject_to(x(:,tn+1)==SS*lambda);
% vl = 0.05*sin(N*h*0.1)+0.15;
% opti.subject_to( u(:,end) == (vl*K{1} + (1-vl)*K{2})*x(:,tn));
opti.subject_to(lambda >= 0);
opti.subject_to(ones(1,length(Qfun))*lambda == 1);

update_t = round(h/ti);
num_a = 0;
num_in = 2;
vl = 0.05*sin(0*0.1*ti)+0.15;
sam_u = u(:,1)+[vl;wr];
for k=1:tn
vl = 0.05*sin((k-1)*0.1*ti)+0.15;
     if num_a == (update_t)
        sam_u = u(:,num_in)+[vl;wr];
        num_a = 0;
        num_in = num_in +1;
    end
  opti.subject_to(x(:,k+1)==F(x(:,k),[sam_u;vl]));
  num_a = num_a + 1;
end

for i = 1:tn
    opti.subject_to(Hx*x(1:2,i) <= bx);
end
for i = 1:N+1
    opti.subject_to(Hu*u(:,i) <= bu)
end

%% ======= Cost Definition ======
% Running Cost
Cost=0;
num_a = 0;
num_in = 2;
vl = 0.05*sin(0*0.1*ti)+0.15;
sam_u = u(:,1)+[vl;wr];
sam_x = x(:,1);
for i=1:tn
    vl = 0.05*sin((i-1)*0.1*ti)+0.15;
    if num_a == (update_t)
        sam_u = u(:,num_in)+[vl;wr];
        sam_x = x(:,i);
        num_a = 0;
        num_in = num_in +1;
    end
    Cost = Cost + sam_x'*Q*sam_x + sam_u'*R*sam_u; 
    num_a = num_a + 1;
end 
Cost = Cost + x(:,tn+1)'*Q*x(:,tn+1);

% Terminal cost as convex combination of stored cost-to-go
Cost = Cost + Qfun*lambda;

%% ======= Looped-functional cost ======
% V1 = x(:,end)'*lP*x(:,end);
% Cost = Cost + V1;

%% Solve
opti.minimize(Cost);
opti.set_value(p,x_t);
opti.solver('ipopt');
sol = opti.solve();

x = sol.value(x);
u = sol.value(u);

uPred = double(u(:,1));

end

