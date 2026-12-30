function xdot = fequ(t,x,k,param)
%debemos calcular el control realimentado, aquí a partir de los parametros
g = param(1); %gravedad
m = param(2); %masa pendulo
M = param(3); %masa carro
L = param(4); %longitud del pendulo

%calculo algunas expresiones que se repiten para evitar repetir los mismos
%calculos una y otra vez
li = 1/L;
csx1 =cos(x(1,1));
snx1 = sin(x(1,1));
den = M + m*(1-csx1^2);
u = -k*x


xdot(1,1) = x(3,1);
xdot(2,1) = x(4,1);
xdot(3,1) = g*li*snx1 + li*m*g*snx1*csx1^2/den - m*x(3,1)^2*snx1*csx1/den...
    -li*u*csx1/den;
xdot(4,1) = -m*g*snx1*csx1/den + m*L*x(3,1)^2*snx1/den +u/den;