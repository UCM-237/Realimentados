% Ejercicio 1a: puntos singulares, linealización y diagrama de fases
%   dx1/dt = x2
%   dx2/dt = -x1 + x2*(1 - x2^2)
% Encontrar los puntos singulares, linealizar en su entorno y determinar
% la naturaleza de dichos puntos.
clear; close all

syms x1 x2 s real

% ecuaciones del sistema y Jacobiano
f = [x2;
     -x1 + x2*(1 - x2^2)];
J = jacobian(f, [x1 x2])

% puntos de equilibrio: puntos en que se anula f
[x10, x20] = solve(f, [x1 x2])

% linealización en cada punto de equilibrio
for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = double(eig(Je))
    D = charpoly(Je, s)
end
% Solo hay un equilibrio, el origen. Polinomio s^2 - s + 1, autovalores
% 1/2 +- j*sqrt(3)/2: parte real positiva -> FOCO INESTABLE. Como el punto
% es hiperbólico, la conclusión vale también para el sistema no lineal.
% El diagrama de fases muestra además un CICLO LÍMITE ESTABLE alrededor del
% origen, algo que la linealización no puede predecir (es una ecuación de
% Rayleigh, pariente de Van der Pol).

% diagrama de fases
figure
hold on
for i = -2:0.5:2
    for j = -2:0.5:2
        [t, x] = ode45(@sistema, [0 50], [i; j]);
        plot(x(:,1), x(:,2))
    end
end
plot(0, 0, 'ko')
xlabel('x_1'); ylabel('x_2')
title('Ejercicio 1a: foco inestable rodeado de un ciclo límite')

function dx = sistema(t, x)
dx = [x(2);
      -x(1) + x(2)*(1 - x(2)^2)];
end
