function [ x_LMPC, u_LMPC, x_cl_out, u_cl_out, IterationCost_out, SS, it_time] = LMPC(x0, x_cl, u_cl, IterationCost, Q, R, N, Iterations, X, U,LMPC_options, ti,h)
%% Learning Model Predictive Control
% This function runs the LMPC for a user-defined number of iterations.
% The input to this functions are:
% - x0: initiol condition used at each iteration
% - SS: the initial safe set constructed using a feasible trajectory
% - (A,B): matrices defining the system dynamics
% - N: LMPC horizon length
% - Iterations: max number of iterations
% - X: polyhedron representng the state constraints
% - U: polyhedron representng the input constraints
% - IterationCost: vector collecting the iteration cost
% - Solver: solver to use for the FTOCP
% Now start iteration loop
j = 1;
SS = x_cl{1};
uSS = u_cl{1};
Qfun= IterationCost{1};
IterationCost_out{1} = IterationCost{1};
x_cl_out{1} = x_cl{1};
u_cl_out{1} = u_cl{1};

list_x0 = [];
it_time=[];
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
        
K{1} = [2.6121   -0.7288   -0.0486
        -0.0459    1.1225    2.6765];
K{2} = [2.6121   -0.7288   -0.0486
        -0.0459    1.1225    2.6765];
vl_max = 0.2;
vl_min = 0.1;
while (j <= Iterations)
    SSQfun = Polyhedron([SS', Qfun']);
    
    SSQfun.computeHRep()
    SSQfun.computeVRep()
    SS = SSQfun.V(:,1:3)';
    Qfun = SSQfun.V(:, end)';
    
    t = 1;      % Initialize time
    x_LMPC(:,t) = x0;  % Initial condition
    update_t = round(h/ti);
    num_a = 0;
    num_in = 2;
    [~, uPred ] = FTOCP(x_LMPC(:,t), N, Q, R, Qfun, SS, X, U, LMPC_options,ti,h);
    vl = 0.05*sin((t-1)*0.1*ti)+0.15;
    LinuPred = uPred+[vl;wr];
    tollerance = 10^(-7);
    exitFlag = 0;
    
    sam_u = LinuPred;
    sam_x = x_LMPC(:,t);
    sam_temp_x=[];
    sam_temp_u=[];
    hold_temp_x=[];
    hold_temp_u=[];
    sam_temp_x = [sam_temp_x sam_x];
    sam_temp_u = [sam_temp_u sam_u];
    tic
    while ( exitFlag == 0 )
        clc
        fprintf('Time step: %d, Iteration: %d, Cost: %13.15f\n', [t, j, IterationCost_out{j}(1)]);
        LinuPred
%         disp(['Time step: ', num2str(t), ', Iteration: ', num2str(j), ' Best Cost: ',num2str(IterationCost_out{j}(1))])
        
        vl = 0.05*sin((t-1)*0.1*ti)+0.15;
            if num_a == (update_t)
                [~, uPred ] = FTOCP(x_LMPC(:,t), N, Q, R, Qfun, SS, X, U, LMPC_options,ti,h);
                num_a = 0;
                LinuPred = uPred +[vl;wr];
                rho1 = (vl_max-vl)/(vl_max-vl_min);
                rho2 = 1-rho1;
                if t >= round(N/ti)+1
                    LinuPred = (rho1*K{1}+rho2*K{2})*x_LMPC(:,t) +[vl;wr];
                end
                sam_x = x_LMPC(:,t);
                sam_u = LinuPred;
                
                sam_temp_x = [sam_temp_x sam_x];
                sam_temp_u = [sam_temp_u sam_u];
            end
        hold_temp_x = [hold_temp_x sam_x];
        hold_temp_u = [hold_temp_u sam_u];
                
        num_a = num_a + 1;

        
        % Update system position
        u_LMPC(:,t) = LinuPred;
        x_LMPC(:,t+1) = full(F(x_LMPC(:,t),[LinuPred;vl]));
        
        t = t + 1;
        
        % Check exits conditions
        if x_LMPC(:,t)'*x_LMPC(:,t) < (tollerance)
            exitFlag = 1;
        end
    end
    temp_t = toc;
    it_time  = [it_time temp_t];
    % Now save the data, update cost and safe set.
    x_cl_out{j+1} = sam_temp_x;
    u_cl_out{j+1} = sam_temp_u;
    IterationCost_out{j+1} = ComputeCost(hold_temp_x, hold_temp_u, Q, R);
    
    SS   = [SS, hold_temp_x];
    Qfun = [Qfun, IterationCost_out{j+1}];

    % increase Iteration index and restart
    j = j + 1;
    if j <= Iterations
        clear x_LMPC
        clear u_LMPC
        clear sam_temp_x
        clear sam_temp_u
        clear sam_x
        clear sam_u
        clear hold_temp_x
        clear hold_temp_u
        clear temp_t
    end
    
end

end