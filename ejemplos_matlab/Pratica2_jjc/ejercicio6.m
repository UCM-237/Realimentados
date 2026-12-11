% Ejercicio 6: función de Lyapunov cuadrática y región de atracción
%   dx1/dt = x2 + 2*x1^2 + x1*x2
%   dx2/dt = -x1 - x2 + x1*x2 + 3*x2^2
% Emplear V = 3/2*x1^2 + x1*x2 + x2^2 como función candidata de Lyapunov
% para estudiar el tipo de estabilidad del sistema. Encontrar el dominio
% de atracción determinado por V.
% (Incluye el diagrama de fases que antes estaba en ej6.m.)
clear; close all

syms x1 x2 s real

f = [x2 + 2*x1^2 + x1*x2;
     -x1 - x2 + x1*x2 + 3*x2^2];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = double(eig(Je))
    D = charpoly(Je, s)
end
% (0,0): s^2 + s + 1 -> FOCO ASINTÓTICAMENTE ESTABLE.
% (1/2,-1/3): s^2 + 5/6 s - 13/6, un autovalor positivo -> PUNTO DE SILLA.
% Solo tiene sentido buscar estabilidad en torno al origen.

% La V del enunciado sale de la ecuación de Lyapunov A'P + PA = -I del
% sistema linealizado. lyap(A,Q) resuelve AX + XA' + Q = 0: pasamos A'.
A = double(subs(J, [x1 x2], [0 0]));
P = lyap(A', eye(2))
V = expand([x1 x2]*P*[x1; x2])

% derivada de Lyapunov a lo largo del sistema NO lineal
Vdot = expand(diff(V, x1)*f(1) + diff(V, x2)*f(2))
% desarrollada así no se ve dónde cambia de signo; sacamos factor común
factor(Vdot)
% Vdot = (x1^2 + x2^2)*(6*(x1 + x2) - 1). El primer factor es positivo
% salvo en el origen, así que Vdot < 0 <=> x1 + x2 < 1/6 (x ~= 0): el
% origen es asintóticamente estable y la recta x1 + x2 = 1/6 es la
% frontera (plano vertical en 3D, recta en el diagrama de fases).
% La parte cuadrática de Vdot es -(x1^2 + x2^2), como corresponde a Q = I;
% los términos cúbicos vienen de la no linealidad y limitan la región.
%
% Estar en el semiplano no basta: una trayectoria podría salir de él.
% Sirven los conjuntos de nivel {V <= c} que quedan enteros dentro del
% semiplano: dentro de ellos V solo puede disminuir, la trayectoria no
% sale y converge al origen. El mayor c es el mínimo de V sobre la recta.
Vrecta = subs(V, x2, 1/6 - x1);
x1m = solve(diff(Vrecta, x1), x1)
x2m = 1/6 - x1m
c = subs(Vrecta, x1, x1m)
% c = 5/216 en (1/18, 1/9): la elipse 3/2*x1^2 + x1*x2 + x2^2 < 5/216 es
% una estimación de la región de atracción del origen.

% comprobación numérica: mínimo de V donde Vdot > 0 en una malla
Vf = matlabFunction(V, 'Vars', [x1 x2]);
Vdotf = matlabFunction(Vdot, 'Vars', [x1 x2]);
[X1, X2] = meshgrid(linspace(-1, 1, 801));
Vg = Vf(X1, X2);
Vdotg = Vdotf(X1, X2);
c_malla = min(Vg(Vdotg > 0))

% Visualización paso a paso: paraboloide V, plano x1 + x2 = 1/6, nivel
% crítico (azul), elipse V = 5/216 (blanca) y círculo x1^2 + x2^2 = 1/72
% (rojo), dibujado a la altura 5/216 solo para compararlo.
nivel = double(c);
[X1p, X2p] = meshgrid(linspace(-0.25, 0.25, 20));
x = linspace(0, 1/6, 5);
y = 1/6 - x;
[xm, zm] = meshgrid(x, [-0.05 -0.025 0 0.025 0.05 0.075 0.1 0.125]);
ym = 1/6 - xm;
r2 = 1/72;
theta = linspace(0, 2*pi, 200);

figure
surf(X1p, X2p, Vf(X1p, X2p), 'FaceAlpha', 0.85)
xlabel('x_1'); ylabel('x_2'); title('Función de Lyapunov V')

figure
surf(X1p, X2p, Vf(X1p, X2p), 'FaceAlpha', 0.85)
hold on
mesh(xm, ym, zm, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.3)
plot3(x, y, nivel*ones(size(x)), 'b', 'LineWidth', 2)
xlabel('x_1'); ylabel('x_2'); title('V y plano límite x_1 + x_2 = 1/6')

figure
surf(X1p, X2p, Vf(X1p, X2p), 'FaceAlpha', 0.85)
hold on
mesh(xm, ym, zm, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.3)
plot3(x, y, nivel*ones(size(x)), 'b', 'LineWidth', 2)
contour3(X1p, X2p, Vf(X1p, X2p), [nivel nivel], 'w', 'LineWidth', 2)
xlabel('x_1'); ylabel('x_2'); title('V, plano límite y curva de nivel crítica')

figure
surf(X1p, X2p, Vf(X1p, X2p), 'FaceAlpha', 0.85)
hold on
mesh(xm, ym, zm, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.3)
plot3(x, y, nivel*ones(size(x)), 'b', 'LineWidth', 2)
contour3(X1p, X2p, Vf(X1p, X2p), [nivel nivel], 'w', 'LineWidth', 2)
plot3(sqrt(r2)*cos(theta), sqrt(r2)*sin(theta), nivel*ones(size(theta)), 'r', 'LineWidth', 2)
xlabel('x_1'); ylabel('x_2'); title('Función de Lyapunov, plano límite y curvas de nivel')

% Sobre el círculo los puntos NO tienen todos el mismo valor de V:
lambda = eig(P);
V_circulo = [min(lambda) max(lambda)]*r2   % V varía entre 0.0096 y 0.0251
%
% ¿Es el círculo una estimación de la región de atracción? Con esta V, no.
% - Elipse V < 5/216: es un conjunto de nivel de V dentro del semiplano
%   Vdot < 0; una trayectoria que empieza dentro no sale y converge. Es la
%   región que CERTIFICA Lyapunov con esta función.
% - Círculo: dentro de él Vdot < 0, pero no es un conjunto de nivel de V y
%   una trayectoria puede salirse de él (p. ej., empezando en 0.95*r en la
%   dirección (1, 0.05) llega a 1.03*r antes de volver).
% La elipse y el círculo se cortan (tocan la recta en (1/18,1/9) y
% (1/12,1/12)) y ninguno contiene al otro. Que los puntos del círculo
% fuera de la elipse converjan lo muestra la simulación, no el teorema.
%
% Procedimiento correcto: dada una región D con Vdot < 0, la estimación es
% el mayor conjunto de nivel {V <= beta} contenido en D.
% - D = círculo: como V >= lambda_min(P)*|x|^2, beta = lambda_min(P)*r^2
%   = (5 - sqrt(5))/288 ~ 0.0096 (elipse verde, mucho más pequeña).
% - D = todo el semiplano: beta = 5/216 ~ 0.0231 (elipse negra).
% Moraleja: conviene tomar como D TODA la región donde Vdot < 0.
beta = min(lambda)*r2

% Diagrama de fases (antes ej6.m). Algunas trayectorias divergen en tiempo
% finito: ode45 avisa y se para. Por eso limitamos la vista a [-1,1]^2.
warning('off')
figure
hold on
for i = -10:10
    for j = -10:10
        [t, xs] = ode45(@sistema, [0 100], [i; j]);
        plot(xs(:,1), xs(:,2))
        plot(i, j, '^')
    end
end
warning('on')
h1 = plot([-10 10], 1/6 - [-10 10], 'k');
h2 = plot(sqrt(r2)*cos(theta), sqrt(r2)*sin(theta), 'r', 'LineWidth', 2);
[~, h3] = contour(X1, X2, Vg, [nivel nivel], 'k', 'LineWidth', 2);
[~, h4] = contour(X1, X2, Vg, [beta beta], 'g--', 'LineWidth', 2);
h5 = plot(1/2, -1/3, 'ro', 'MarkerFaceColor', 'r');
axis([-1 1 -1 1]); axis square
xlabel('x_1'); ylabel('x_2')
title('Diagrama de fases y estimaciones de la región de atracción')
legend([h1 h2 h3 h4 h5], {'x_1 + x_2 = 1/6 (frontera de dV/dt < 0)', ...
    'círculo x_1^2 + x_2^2 = 1/72', 'elipse V = 5/216', ...
    'elipse V = \lambda_{min}(P)/72', 'equilibrio inestable (1/2, -1/3)'}, ...
    'Location', 'southwest')
% El dominio garantizado por V es muy pequeño comparado con la región de
% atracción real. Copia ampliada para ver la elipse:
ax2 = copyobj(gca, figure);
axis(ax2, [-0.25 0.25 -0.25 0.25])

function dx = sistema(t, x)
dx = [x(2) + 2*x(1)^2 + x(1)*x(2);
      -x(1) - x(2) + x(1)*x(2) + 3*x(2)^2];
end
