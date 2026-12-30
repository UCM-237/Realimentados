function ej2
%ejercico 2
clear all
close all
syms x1 x2 real
f(1,1) = 3*x2;
f(2,1) = -x1+x2*(4-x1^2-3*x2^2);
%puntos de equilibrio:
[x10,x20] = solve(f,[x1 x2])
X0 = [x10 x20]
%calculamos el jacobiano
J = jacobian(f)
%el jacobiano ya nos canta quie es inestable
Je = subs(J,{x1,x2},X0)
E = double(eig(Je))

% Liapunov
V = x1^2/2+x2^2/2
grV = gradient(V)
%calulamos la derivada de lee
dotV = grV'*f
%con el resultado se pueden hacer estimas de signos y de lo que pasa
%segun se esté o no dentro de la elipse...

%dibjamos el diagrama de fases
%definimos un amatriz d epuntos de inicio
x01 = -5:0.5:5;
x02 = x01;
[x01m,x02m] = meshgrid(x01,x02)
final = size(x01m,1)*size(x02m,2)
plot(x01m,x02m,'o')
hold on
for i = 1:final
    [t,x] = ode45(@ej2s,[0 10],[x01m(i);x02m(i)]);
    plot(x(:,1),x(:,2))
end
%por último pintamos la elipse
x1eli = -2:0.01:2;
x2elip = sqrt(4/3-x1eli.^2/3);
x2elin = -sqrt(4/3-x1eli.^2/3);
plot(x1eli,x2elip,'k','LineWidth',2)
plot(x1eli,x2elin,'k','LineWidth',2)
end
%funcion auxiliar para guardar el sistema
function dotx = ej2s(t,x)
dotx(1,1) = 3*x(2,1);
dotx(2,1) = -x(1,1) + x(2,1)*(4-x(1,1)^2-3*x(2,1)^2);
end