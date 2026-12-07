function [U, X, Q, R] = DefineSystem()
% Set cost function
Q = 10*[1 0 0;
    0 1 0;
    0 0 0.1];
  
R = 1*[1 0;
         0 1];
% Define the system matrices

% Define the input constraint set U
Val_U =5;

U = Polyhedron([Val_U Val_U; Val_U -Val_U; -Val_U -Val_U; -Val_U Val_U]);

% Define the Recovery input constraint set R
% Define the state constraint set X

x_max = 2;
v_max = 2;

X = Polyhedron([x_max v_max; x_max -v_max; -x_max -v_max; -x_max v_max]);
end