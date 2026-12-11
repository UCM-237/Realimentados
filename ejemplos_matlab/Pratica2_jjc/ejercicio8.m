% Ejercicio 8: dominio de atracción con dos funciones candidatas
%   dx1/dt = -x1 + x2
%   dx2/dt = -x1 + x2^2
% Encontrar un dominio de atracción probando las funciones de Lyapunov
%   V1 = x1^2 + x2^2,    V2 = x1^2 - x1*x2 + 3/2*x2^2
clear; close all

syms x1 x2 s real

f = [-x1 + x2;
     -x1 + x2^2];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = double(eig(Je))
    D = charpoly(Je, s)
end
% (0,0): s^2 + s + 1 -> FOCO ASINTÓTICAMENTE ESTABLE.
% (1,1): s^2 - s - 1, autovalores (1 +- sqrt(5))/2 -> PUNTO DE SILLA.

% Primera candidata
V1 = x1^2 + x2^2;
V1dot = simplify(diff(V1, x1)*f(1) + diff(V1, x2)*f(2))
% V1dot = 2*(x2^3 - x1^2). Sobre el eje x1 = 0 vale 2*x2^3 > 0 para
% cualquier x2 > 0, por pequeño que sea: NO hay ningún entorno del origen
% con V1dot <= 0 y V1 no sirve ni para probar la estabilidad local (su
% parte cuadrática, -2*x1^2, solo es semidefinida).

% Segunda candidata: V2 es la solución de la ecuación de Lyapunov
% A'P + PA = -I del sistema linealizado. lyap(A,Q) resuelve
% AX + XA' + Q = 0, así que pasamos A'.
A = double(subs(J, [x1 x2], [0 0]));
P = lyap(A', eye(2))
V2 = expand([x1 x2]*P*[x1; x2])
V2dot = expand(diff(V2, x1)*f(1) + diff(V2, x2)*f(2))
% Agrupando: V2dot = -x1^2 - x2^2*(1 + x1 - 3*x2). Por debajo de la recta
% x2 = (x1 + 1)/3 los dos términos son negativos y V2dot < 0 (salvo en el
% origen): el origen es ASINTÓTICAMENTE ESTABLE.

% Dominio de atracción: el mayor c tal que la elipse V2 < c quede por
% debajo de la recta es el mínimo de V2 sobre x1 = 3*x2 - 1
Vrecta = subs(V2, x1, 3*x2 - 1);
x2m = solve(diff(Vrecta, x2), x2)
x1m = 3*x2m - 1
c = subs(Vrecta, x2, x2m)
% c = 1/6: el dominio de atracción es la elipse
% x1^2 - x1*x2 + 3/2*x2^2 < 1/6, tangente a la recta en (0, 1/3).

% comprobación numérica: mínimo de V donde Vdot > 0 en una malla
% (con V1 da prácticamente 0, confirmando que V1 no sirve)
V1f = matlabFunction(V1, 'Vars', [x1 x2]);
V1dotf = matlabFunction(V1dot, 'Vars', [x1 x2]);
V2f = matlabFunction(V2, 'Vars', [x1 x2]);
V2dotf = matlabFunction(V2dot, 'Vars', [x1 x2]);
[X1, X2] = meshgrid(linspace(-2, 2, 801));
V1g = V1f(X1, X2);  V1dotg = V1dotf(X1, X2);
V2g = V2f(X1, X2);  V2dotg = V2dotf(X1, X2);
c_V1 = min(V1g(V1dotg > 0))
c_V2 = min(V2g(V2dotg > 0))

% Sobre el círculo: la mayor bola centrada en el origen por debajo de la
% recta x1 - 3*x2 + 1 = 0 tiene radio igual a la distancia de la recta al
% origen, r = 1/sqrt(10), y la toca en (-1/10, 3/10) (la versión antigua
% de este fichero decía, por error, (-1/10, -3/10)). En ella V2dot < 0,
% pero, igual que en el ejercicio 6, la bola NO es por sí misma un dominio
% de atracción: no es un conjunto de nivel de V2 y no está contenida en la
% elipse. La estimación válida que se deduce de ella es
% V2 < lambda_min(P)*r^2.
r2 = 1/10;
lambda = eig(P);
maxV2_circulo = max(lambda)*r2
c_bola = min(lambda)*r2

% diagrama de fases
theta = linspace(0, 2*pi, 200);
figure
hold on
for i = -1:0.2:1
    for j = -1:0.25:1
        [t, x] = ode45(@sistema, [0 5], [i; j]);
        plot(x(:,1), x(:,2))
        plot(i, j, 'or')
    end
end
plot([-1 1], ([-1 1] + 1)/3, 'k')
contour(X1, X2, V2g, double([c c]), 'r', 'LineWidth', 2)
plot(sqrt(r2)*cos(theta), sqrt(r2)*sin(theta), 'b--')
plot(1, 1, 'ko', 'MarkerFaceColor', 'k')
axis([-1 1 -1 1]); axis square
xlabel('x_1'); ylabel('x_2')
title('Ejercicio 8: dominio de atracción V_2 < 1/6 (rojo)')
% Las trayectorias que empiezan en la elipse roja van al origen. La región
% de atracción real es mucho mayor: está limitada por la variedad estable
% del punto de silla (1,1); las trayectorias que pasan por encima divergen.

function dx = sistema(t, x)
dx = [-x(1) + x(2);
      -x(1) + x(2)^2];
end
