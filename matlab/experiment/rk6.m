function dx=rk6(x,u,T,vl,wrt)
k1=Nplant(x,u,vl,wrt)*T;
k2=Nplant(x+k1*0.5,u,vl,wrt)*T;
k3=Nplant(x+k2*0.5,u,vl,wrt)*T;
k4=Nplant(x+k3,u,vl,wrt)*T;
dx=x + ((k1+k4)/6+(k2+k3)/3);