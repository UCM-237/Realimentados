% Ejercicio 4: región de atracción del oscilador de Van der Pol en tiempo
% invertido
%   dx1/dt = x2
%   dx2/dt = -x1 + x2*(x1^2 - 1)
% Encontrar el dominio de atracción de su punto de equilibrio.
clear; close all

syms x1 x2 s real

f = [x2;
     -x1 + x2*(x1^2 - 1)];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = double(eig(Je))
    D = charpoly(Je, s)
end
% Único equilibrio, el origen. Polinomio s^2 + s + 1: FOCO ASINTÓTICAMENTE
% ESTABLE. La linealización no dice nada sobre el tamaño de su región de
% atracción; para estimarla usamos funciones de Lyapunov.
%
% Método: si V es definida positiva y Omega_c = {V < c} es acotado y está
% contenido (salvo el origen) en la región donde dV/dt < 0, Omega_c es
% positivamente invariante y toda trayectoria que empiece en él va al
% origen. El mayor c válido es el menor valor de V donde dV/dt > 0 (los
% puntos con dV/dt = 0 se tratan con LaSalle).

% Primera candidata
V1 = x1^2 + x2^2;
V1dot = simplify(diff(V1, x1)*f(1) + diff(V1, x2)*f(2))
% V1dot = 2*x2^2*(x1^2 - 1) <= 0 en la franja |x1| < 1 y se anula en x2 = 0.
% El mayor círculo dentro de la franja es el círculo unidad (c = 1).
% LaSalle: si x2 = 0 permanentemente, dx2/dt = -x1 = 0, así que solo el
% origen puede quedarse en {V1dot = 0}. El círculo unidad x1^2 + x2^2 < 1
% es una estimación de la región de atracción.

% Segunda candidata: función de Lyapunov del sistema linealizado,
% A'P + PA = -I. lyap(A,Q) resuelve AX + XA' + Q = 0, así que pasamos A'.
A = double(subs(J, [x1 x2], [0 0]));
P = lyap(A', eye(2))
V2 = expand([x1 x2]*P*[x1; x2])
V2dot = expand(diff(V2, x1)*f(1) + diff(V2, x2)*f(2))
% V2dot = -(x1^2 + x2^2) + x1^2*x2*(x1 + 2*x2). La parte cuadrática
% (-x'Qx con Q = I) asegura V2dot < 0 cerca del origen; el término de
% cuarto grado la estropea lejos. Buscamos el mayor c numéricamente: el
% mínimo de V2 en los puntos de una malla donde V2dot > 0 (aproximación
% de malla: el valor exacto es algo menor).
V2f = matlabFunction(V2, 'Vars', [x1 x2]);
V2dotf = matlabFunction(V2dot, 'Vars', [x1 x2]);
[X1, X2] = meshgrid(linspace(-3, 3, 601));
V2g = V2f(X1, X2);
V2dotg = V2dotf(X1, X2);
c2 = min(V2g(V2dotg > 0))
% c ~ 2.3: la elipse 3/2*x1^2 + x1*x2 + x2^2 < 2.3 es otra estimación,
% bastante mayor que el círculo unidad.

% Comparación con la región de atracción real. El ciclo límite estable de
% Van der Pol pasa a ser INESTABLE al invertir el tiempo y es exactamente
% la frontera de la región de atracción del origen. Lo dibujamos
% integrando hacia atrás en el tiempo (de t = 0 a t = -10).
figure
hold on
for i = -4:0.5:4
    for j = -4:0.5:4
        [t, x] = ode45(@sistema, [0 -10], [i; j]);
        plot(x(:,1), x(:,2), 'Color', [0.6 0.6 0.6])
    end
end
contour(X1, X2, X1.^2 + X2.^2, [1 1], 'b', 'LineWidth', 2)
contour(X1, X2, V2g, [c2 c2], 'g', 'LineWidth', 2)
contour(X1, X2, V2dotg, [0 0], 'r--')
axis([-4 4 -4 4]); axis square; grid on
xlabel('x_1'); ylabel('x_2')
title('Ciclo límite (gris), V_1 < 1 (azul), V_2 < c (verde), dV_2/dt = 0 (rojo)')
% Las dos estimaciones quedan dentro del ciclo límite: son válidas pero
% conservadoras. La de V2, tangente a la curva dV2/dt = 0, es mejor.

% Comprobación hacia delante: trayectorias durante 1 s y círculo unidad
figure
hold on
for i = -1.5:0.2:1.5
    for j = -1.5:0.2:1.5
        [t, x] = ode45(@sistema, [0 1], [i; j]);
        plot(i, j, 'xr')
        plot(x(:,1), x(:,2))
    end
end
theta = linspace(0, 2*pi, 200);
plot(cos(theta), sin(theta), 'b', 'LineWidth', 2)
axis([-2 2 -2 2]); axis square; grid on
xlabel('x_1'); ylabel('x_2')
title('Trayectorias durante 1 s y círculo unidad')

function dx = sistema(t, x)
dx = [x(2);
      -x(1) + x(2)*(x(1)^2 - 1)];
end
