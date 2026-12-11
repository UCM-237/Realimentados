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
    E = double(eig(Je))
    D = charpoly(Je, s)
end
% (0,0): autovalores +-1 -> PUNTO DE SILLA (sus variedades son los ejes).
% (1,1): autovalores +-j -> la linealización es un centro, pero el punto
% NO es hiperbólico y la linealización no decide.
% Buscamos una magnitud conservada: H = x1 - log(x1) + x2 - log(x2)
H = x1 - log(x1) + x2 - log(x2);
Hdot = simplify(diff(H, x1)*f(1) + diff(H, x2)*f(2))
% Hdot = 0: H es constante sobre las trayectorias y tiene un mínimo en
% (1,1), así que las órbitas del primer cuadrante son curvas cerradas:
% (1,1) es un CENTRO también en el sistema no lineal (estable, pero no
% asintóticamente estable; no hay ciclo límite).

% Diagrama de fases. Fuera del primer cuadrante hay soluciones que divergen
% muy deprisa y hacen inestable al integrador, así que simulamos por
% cuadrantes con tiempos distintos (los ejes son invariantes).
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
title('Ejercicio 1c: silla en (0, 0) y centro en (1, 1)')

function dx = sistema(t, x)
dx = [x(1)*(1 - x(2));
      x(2)*(x(1) - 1)];
end
