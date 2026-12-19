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
    E = eig(Je)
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

% malla solo para dibujar curvas de nivel de V
Vf = matlabFunction(V, 'Vars', [x1 x2]);
[X1, X2] = meshgrid(linspace(-1, 1, 401));
Vg = Vf(X1, X2);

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
% Elipse V = c, con c = 5/216, dibujada a partir de su ecuación. Despejando x2 de
%   x2^2 + x1*x2 + (3/2*x1^2 - c) = 0  ->  x2 = (-x1 ± sqrt(4c - 5*x1^2))/2,  con 4c = 20/216.
% El signo + da una mitad y el - la otra. La raíz es real si 5*x1^2 <= 4c,
% es decir, |x1| <= sqrt(4c/5) = sqrt(4/216): ese es el rango de x1.
% También se puede dibujar con contour sobre una malla: así se hace más
% abajo con la segunda elipse, V = lambda_min(P)*r^2, en el diagrama de fases.
x1cu = linspace(-sqrt(4/216), sqrt(4/216), 200);
x2cu1 = (-x1cu + sqrt(max(20/216 - 5*x1cu.^2, 0)))/2;
x2cu2 = (-x1cu - sqrt(max(20/216 - 5*x1cu.^2, 0)))/2;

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
plot3(x1cu, x2cu1, nivel*ones(size(x1cu)), 'w', 'LineWidth', 2)
plot3(x1cu, x2cu2, nivel*ones(size(x1cu)), 'w', 'LineWidth', 2)
xlabel('x_1'); ylabel('x_2'); title('V, plano límite y curva de nivel crítica')

figure
surf(X1p, X2p, Vf(X1p, X2p), 'FaceAlpha', 0.85)
hold on
mesh(xm, ym, zm, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.3)
plot3(x, y, nivel*ones(size(x)), 'b', 'LineWidth', 2)
plot3(x1cu, x2cu1, nivel*ones(size(x1cu)), 'w', 'LineWidth', 2)
plot3(x1cu, x2cu2, nivel*ones(size(x1cu)), 'w', 'LineWidth', 2)
plot3(sqrt(r2)*cos(theta), sqrt(r2)*sin(theta), nivel*ones(size(theta)), 'r', 'LineWidth', 2)
xlabel('x_1'); ylabel('x_2'); title('Función de Lyapunov, plano límite y curvas de nivel')

% Sobre el círculo los puntos NO tienen todos el mismo valor de V: varía
% entre lambda_min(P)*r^2 y lambda_max(P)*r^2. ¿Por qué?
% 1. P es la matriz de la forma cuadrática V = x'*P*x (la que genera el
%    paraboloide); el término cruzado x1*x2 sale de sus elementos fuera de
%    la diagonal. P es simétrica: sus autovectores son perpendiculares.
%    Girando los ejes para alinearlos con ellos (coordenadas y1, y2), P es
%    diagonal y desaparece el término cruzado, en el paraboloide y en sus
%    curvas de nivel: V = lambda_min*y1^2 + lambda_max*y2^2, con
%    lambda = (5 -+ sqrt(5))/4 ~ 0.69, 1.81. Por eso los ejes de las
%    elipses V = c son los autovectores, con semiejes sqrt(c/lambda_min)
%    (el largo) y sqrt(c/lambda_max) (el corto).
% 2. Un giro no cambia las distancias: sobre el círculo y1^2 + y2^2 = r^2.
%    Sustituyendo y1^2 = r^2 - y2^2:
%      V = lambda_min*r^2 + (lambda_max - lambda_min)*y2^2.
% 3. Al recorrer el círculo, y2^2 va de 0 a r^2, así que V va de
%    lambda_min*r^2 (dirección del autovector de lambda_min) a
%    lambda_max*r^2 (dirección del autovector de lambda_max).
% Intuición: la elipse V = c es larga donde V crece despacio (lambda_min) y
% estrecha donde crece deprisa (lambda_max). El círculo queda dentro de la
% elipse donde esta es larga y se sale donde es estrecha.
% En general, lambda_min*|x|^2 <= V(x) <= lambda_max*|x|^2 para todo x
% (se usa más abajo).
lambda = eig(P);   % P simétrica: autovalores reales y ordenados de menor a mayor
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
%   Es la construcción de la bola B_r de la demostración del teorema; con V
%   cuadrática esa bola no hace falta (ver ejercicio 4) y da peor estimación.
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
h3 = plot(x1cu, x2cu1, 'k', 'LineWidth', 2);
plot(x1cu, x2cu2, 'k', 'LineWidth', 2)
% Esta elipse se dibuja con contour, no a partir de su ecuación como la de
% V = 5/216 (más arriba).
% contour con [c c]: solo la curva de nivel Vg = c, interpolando en la malla
% (un número solo sería el número de curvas; el valor debe ser double)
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

% ¿Qué trayectorias convergen y cuáles divergen? En el diagrama de fases
% anterior ya aparecen trayectorias que divergen (salen de la ventana por
% arriba a la izquierda y por la derecha), pero con un color por
% trayectoria, y casi todas empezando fuera de la ventana, no se distingue
% cuáles van al origen y cuáles se escapan, ni dónde está la frontera.
% Simulamos desde una malla más fina en [-2,2]^2 y coloreamos cada
% trayectoria según acaba: AZUL si llega al origen, ROJO si diverge. Basta con mirar el último punto calculado: si no está cerca
% del origen, la solución se ha alejado (ode45 se para al divergir en
% tiempo finito). La frontera entre las dos zonas pasa por el punto de
% silla (1/2, -1/3): es la frontera de la región de atracción real. La
% elipse de Lyapunov queda muy dentro de la zona azul.
warning('off')
figure
hold on
for i = -2:0.25:2
    for j = -2:0.25:2
        [t, xs] = ode45(@sistema, [0 30], [i; j]);
        if norm(xs(end, :)) < 0.1      % ¿el último punto está cerca del origen?
            color = 'b';
        else
            color = 'r';
        end
        plot(xs(:,1), xs(:,2), color)
        plot(i, j, 'k.')
    end
end
warning('on')
plot(x1cu, x2cu1, 'k', 'LineWidth', 2)
plot(x1cu, x2cu2, 'k', 'LineWidth', 2)
plot(1/2, -1/3, 'ko', 'MarkerFaceColor', 'k')
axis([-2 2 -2 2]); axis square; grid on
xlabel('x_1'); ylabel('x_2')
title('Trayectorias que convergen al origen (azul) y que divergen (rojo)')

function dx = sistema(t, x)
dx = [x(2) + 2*x(1)^2 + x(1)*x(2);
      -x(1) - x(2) + x(1)*x(2) + 3*x(2)^2];
end
