% Ejercicio 8: dominio de atracción con dos funciones candidatas
%   dx1/dt = -x1 + x2
%   dx2/dt = -x1 + x2^2
% Encontrar un dominio de atracción probando las funciones de Lyapunov
%   V1 = x1^2 + x2^2,    V2 = x1^2 - x1*x2 + 3/2*x2^2
%
% Nota: es casi el ejercicio 6. Con el cambio z1 = x2, z2 = -x1 el sistema
% queda dz1/dt = z2 + z1^2, dz2/dt = -z1 - z2: su parte lineal es la del
% ejercicio 6, y V2 se convierte en 3/2*z1^2 + z1*z2 + z2^2, la V del 6.
% Cambia la parte no lineal: aquí la recta que limita la zona Vdot < 0 es
% solo una condición SUFICIENTE (no la frontera exacta como en el 6), y el
% ejercicio empieza probando una candidata que no sirve (V1).
clear; close all

syms x1 x2 s real

f = [-x1 + x2;
     -x1 + x2^2];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = eig(Je)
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
% Es una condición suficiente: por encima de la recta V2dot también puede
% ser negativa (en (-3, 1/2) vale -65/8). A diferencia del ejercicio 6, la
% recta no es la frontera exacta de V2dot < 0: la elipse que obtendremos es
% conservadora incluso para esta V2.

% Dominio de atracción: el mayor c tal que la elipse V2 < c quede por
% debajo de la recta. Misma técnica que en el ejercicio 6:
% 1. sustituimos la recta x1 = 3*x2 - 1 en V2: queda una función de x2
%    solo (el corte del paraboloide con el plano vertical de la recta);
% 2. buscamos su mínimo derivando respecto a x2 e igualando a cero;
% 3. ese mínimo es el mayor c: la elipse V2 = c es tangente a la recta en
%    ese punto, y cualquier c mayor la cortaría.
Vrecta = subs(V2, x1, 3*x2 - 1);
x2m = solve(diff(Vrecta, x2), x2)
x1m = 3*x2m - 1
c = subs(Vrecta, x2, x2m)
% c = 1/6: el dominio de atracción es la elipse
% x1^2 - x1*x2 + 3/2*x2^2 < 1/6, tangente a la recta en (0, 1/3).

% Sobre el círculo: la mayor bola centrada en el origen por debajo de la
% recta x1 - 3*x2 + 1 = 0 tiene radio igual a la distancia de la recta al
% origen, r = 1/sqrt(10), y la toca en (-1/10, 3/10). En ella V2dot < 0,
% pero, igual que en el ejercicio 6, la bola NO es por sí misma un dominio
% de atracción: no es un conjunto de nivel de V2 y no está contenida en la
% elipse. La estimación válida que se deduce de ella es
% V2 < lambda_min(P)*r^2.
r2 = 1/10;
lambda = eig(P);   % P simétrica: autovalores reales y ordenados de menor a mayor
maxV2_circulo = max(lambda)*r2
c_bola = min(lambda)*r2

% diagrama de fases (la malla solo sirve para dibujar la elipse)
V2f = matlabFunction(V2, 'Vars', [x1 x2]);
[X1, X2] = meshgrid(linspace(-1, 1, 401));
V2g = V2f(X1, X2);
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
% Las trayectorias que empiezan en la elipse roja van al origen.

% ¿Qué trayectorias convergen y cuáles divergen? Como en el ejercicio 6,
% simulamos desde una malla en [-2,2]^2 y coloreamos cada trayectoria según
% acaba: AZUL si llega al origen, ROJO si diverge (si el último punto no
% está cerca del origen, la solución se ha alejado; ode45 se para al
% divergir). La frontera pasa por el punto de silla (1,1): es su VARIEDAD
% ESTABLE (las dos curvas que desembocan en la silla, como en el
% ejercicio 7) y es la frontera de la región de atracción real. La elipse
% V2 < 1/6 queda muy dentro de la zona azul.
warning('off')
figure
hold on
for i = -2:0.25:2
    for j = -2:0.25:2
        [t, x] = ode45(@sistema, [0 30], [i; j]);
        if norm(x(end, :)) < 0.1      % ¿el último punto está cerca del origen?
            color = 'b';
        else
            color = 'r';
        end
        plot(x(:,1), x(:,2), color)
        plot(i, j, 'k.')
    end
end
warning('on')
contour(X1, X2, V2g, double([c c]), 'k', 'LineWidth', 2)   % elipse V2 = 1/6
plot(1, 1, 'ko', 'MarkerFaceColor', 'k')
axis([-2 2 -2 2]); axis square; grid on
xlabel('x_1'); ylabel('x_2')
title('Trayectorias que convergen al origen (azul) y que divergen (rojo)')

function dx = sistema(t, x)
dx = [-x(1) + x(2);
      -x(1) + x(2)^2];
end
