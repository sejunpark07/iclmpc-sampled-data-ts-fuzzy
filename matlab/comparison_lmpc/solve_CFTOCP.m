function [ sam_temp_x, sam_temp_u, hold_temp_x, hold_temp_u, con_x] = solve_CFTOCP(x_t, N, Q, R, X, U,ti,h)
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

% Total n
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

Cost=0;
update_t = round(h/ti);
num_a = 0;
num_in = 2;
vl = 0.05*sin(0*0.1*ti)+0.15;
sam_u = u(:,1)+[vl;wr];
sam_x = x(:,1);
for i=1:tn
    vl = 0.05*sin((i-1)*0.1*ti)+0.15;
    if num_a == (update_t)
        sam_u = u(:,num_in)+[vl;wr];
        num_a = 0;
        num_in = num_in +1;
        sam_x = x(:,i);
    end
Cost = Cost + sam_x'*Q*sam_x + sam_u'*R*sam_u; 
num_a = num_a + 1;
end 
Cost = Cost + x(:,tn+1)'*Q*x(:,tn+1);

%% ======= Looped-functional cost ======
V1 = x(:,end)'*lP*x(:,end);
Cost = Cost + V1;

opti.minimize(Cost);
% Select state and input constraints matrices from polyhedrons
Hx  = X.A;  bx  = X.b;
Hu  = U.A;  bu  = U.b;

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

% System Dynamics
for i = 1:tn
    opti.subject_to(Hx*x(1:2,i) <= bx);
end

for i = 1:N+1
    opti.subject_to(Hu*u(:,i) <= bu)
end


opti.subject_to(x(:,1)==p);
opti.subject_to(x(:,tn+1)'*lP*eye(3)*x(:,tn+1)<=1);
opti.subject_to(x(:,tn+1)==[0;0;0]);
% opti.subject_to( u(:,end) == (theta1*K{1} + (1-theta1)*K{2})*x(:,end));
% opti.subject_to(0 <= theta1 <= 1);
opti.set_value(p,x_t);

opti.solver('ipopt');
sol = opti.solve();


x = sol.value(x);
u = sol.value(u);
con_x = [];
for i = 1:(tn+1)
    con_x = [con_x double(x(:,i))];
end

u_cl = [];
num_a = 0;
num_in = 2;
vl = 0.05*sin(0*0.1*ti)+0.15;
sam_u = u(:,1)+[vl;wr];
sam_x = double(x(:,1));
sam_temp_x = [];
sam_temp_u = [];
hold_temp_x =[];
hold_temp_u = [];
for i = 1:(tn)
vl = 0.05*sin((i-1)*0.1*ti)+0.15;
    if num_a == (update_t)
        sam_u = double(u(:,num_in))+[vl;wr];
        sam_x = double(x(:,i));
        num_a = 0;
        num_in = num_in +1;
        sam_temp_x = [sam_temp_x sam_x];
        sam_temp_u = [sam_temp_u sam_u];
    end
    hold_temp_x = [hold_temp_x sam_x];
    hold_temp_u = [hold_temp_u sam_u];
    
    num_a = num_a + 1;

end

end

