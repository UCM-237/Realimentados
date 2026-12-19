% Ejercicio 1c: puntos singulares, linealización y diagrama de fases
%   dx1/dt = x1*(1 - x2)
%   dx2/dt = x2*(x1 - 1)
% (modelo presa-depredador de Lotka-Volterra)
clear; close all

syms x1 x2 s real

f = [x1*(1 - x2);
     x2*(x1 - 1)];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = eig(Je)
    D = charpoly(Je, s)
end
% (0,0): autovalores 1 y -1, reales de signo contrario -> PUNTO DE SILLA,
% inestable.
% (1,1): autovalores +-j, con parte real nula -> la linealización NO permite
% concluir nada sobre la estabilidad de este punto en el sistema no lineal.

% Diagrama de fases. Fuera del primer cuadrante hay soluciones que divergen
% muy deprisa y hacen inestable al integrador, así que simulamos por
% cuadrantes con tiempos distintos.
options = odeset('MaxStep', 1e-3);
cuadrantes = {0:0.5:3,  0.001:0.5:3, 10;
              -3:0.5:0, 0:0.5:3,     1;
              -3:0.5:0, -3:0.5:0,    0.5;
              0:0.5:3,  -3:0.5:0,    0.3};
figure
hold on
for k = 1:size(cuadrantes, 1)
    [rango1, rango2, tf] = cuadrantes{k, :};
    for i = rango1
        for j = rango2
            [t, x] = ode45(@sistema, [0 tf], [i; j], options);
            plot(x(:,1), x(:,2))
        end
    end
end
plot([0 1], [0 1], 'ko')
xlabel('x_1'); ylabel('x_2')
title('Ejercicio 1c: diagrama de fases')

function dx = sistema(t, x)
dx = [x(1)*(1 - x(2));
      x(2)*(x(1) - 1)];
end
