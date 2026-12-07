function dx=Nplant(x,u,vl,wrt)
global wr
dx(1,1) = u(2)*x(2)+vl-u(1);
dx(2,1) = -u(2)*x(1)+vl*x(3);
dx(3,1) = wrt-u(2);
% dx = dx';


