function ejercicio2
close all
clear all
syms x1 x2 real
f = [x1*(16*x1^2+4*x2^2-1)-x2; 4*x1+x2*(16*x1^2+4*x2^2-1)]
[sx1,sx2]=solve(f,[x1,x2])
%La unica solucion real, es 0 0.
%podemos analizar su estabilidad empleando liapunov
J=jacobian(f,[x1,x2])
%Jacobiano en el origen
Je = subs(J,{x1,x2},[sx1(1,1) sx2(1,1)])
E = double(eig(Je)) %parte real nevativa foco esstable


%aplicamos el liapunov de que cabría esperar que aplicaramos
V = 4*x1^2 + x2^2 
grV = gradient(V)
dotv =grV'*f

%Vasta mirar y simplificar a mano pa darse cuenta de lo que pasa

%Integramos el sistema empezando en un punto del conjunto invariante...
%integramos en un cuadro de -3 3 -3 3
options = odeset('RelTol',1e-15)
x0 = [1/4;0]


[t,x] = ode45(@(t,x)funcioncilla(t,x),[0 20],x0,options);
plot(x(:,1),x(:,2))
figure()
hold on
%y ahora exploramos el espacio circundante a ver que pasa
x10 = -0.5:0.125:0.5;
x20 = -0.75:0.125:0.75;
for i = 1:length(x10)
    for j = 1:length(x20)
        [t,x] = ode45(@(t,x)funcioncilla(t,x),[0 4],[x10(i);x20(j)]);%,options);
        plot(x10(i),x20(j),'*')
        plot(x(:,1),x(:,2))  
    end
end
        axis([-1,1,-1,1])
end



function dotx = funcioncilla(t,x)
dotx(1,1) = x(1,1)*(16*x(1,1)^2+4*x(2,1)^2-1)-x(2,1);
dotx(2,1) = 4*x(1,1)+x(2,1)*(16*x(1,1)^2+4*x(2,1)^2-1);
end