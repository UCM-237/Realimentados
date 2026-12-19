% Ejercicio 3: modelo caótico de Rössler
%   dx1/dt = x1 - x1*x2 - x3
%   dx2/dt = x1^2 - a*x2
%   dx3/dt = b*x1 - c*x3
% Encontrar sus puntos de equilibrio y linealizar en torno a ellos. Para
% a = 0.1, b = 0.1, c = 14 discutir su estabilidad. Simular para distintas
% condiciones iniciales y representar la evolución temporal de las
% variables de estado y el diagrama de fases.
clear; close all

syms x1 x2 x3 s real
syms a b c positive

f = [x1 - x1*x2 - x3;
     x1^2 - a*x2;
     b*x1 - c*x3];
J = jacobian(f, [x1 x2 x3])

% equilibrios con a, b, c simbólicos
[x10, x20, x30] = solve(f, [x1 x2 x3])
% Además del origen hay dos equilibrios simétricos,
% x1 = +-sqrt(a*(c-b)/c), x2 = (c-b)/c, x3 = b*x1/c, que existen si c > b.
% Los autovalores con a, b, c simbólicos son raíces de un polinomio de
% grado 3 y sus expresiones son enormes: sustituimos ya los valores del
% enunciado (como fracciones, para que el cálculo siga siendo exacto).

fn = subs(f, [a b c], [sym(1)/10, sym(1)/10, 14]);
Jn = jacobian(fn, [x1 x2 x3]);
[x10, x20, x30] = solve(fn, [x1 x2 x3]);
x0n = double([x10, x20, x30])

for i = 1:length(x10)
    Je = subs(Jn, [x1 x2 x3], [x10(i) x20(i) x30(i)]);
    C = charpoly(Je)                  % coeficientes [1 a2 a1 a0]
    a2a1 = double(C(2)*C(3)), a0 = double(C(4))
    E = double(eig(Je))
end
% Los autovalores exactos de los focos son raíces de un polinomio de grado
% 3 y no se pueden leer; usamos Routh-Hurwitz con los coeficientes. Para
% s^3 + a2*s^2 + a1*s + a0, todas las raíces tienen parte real negativa si
% y solo si todos los coeficientes son positivos y además a2*a1 > a0.
% Origen: coeficientes [1, 13.1, -12.6, -1.39], hay negativos -> INESTABLE.
%   Autovalores 0.993, -0.1, -13.99 -> PUNTO DE SILLA.
% (+-0.315, 0.993, +-0.0023): coeficientes [1, 1973/140, 2237/1400, 139/50],
%   todos positivos y a2*a1 = 22.5 > a0 = 2.78 -> ASINTÓTICAMENTE ESTABLES.
%   Autovalores -0.05 +- 0.443j y -13.99 -> FOCOS (espiral lenta).
% Con estos parámetros el sistema NO es caótico: las trayectorias que
% salen de cerca del origen acaban en uno de los dos focos.

% simulación
param = [0.1 0.1 14];
condiciones = [0.01 0.01 1; -0.01 -0.01 -1; 2 2 2; -3 1 0];
opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-9, 'MaxStep', 0.01);
sol = cell(size(condiciones, 1), 1);
for k = 1:size(condiciones, 1)
    [t, x] = ode45(@(t,x) sistema(t, x, param), [0 300], condiciones(k,:)', opts);
    sol{k} = {t, x};
end

% evolución temporal
figure
for n = 1:3
    subplot(3, 1, n)
    hold on
    for k = 1:numel(sol)
        plot(sol{k}{1}, sol{k}{2}(:, n))
    end
    ylabel(sprintf('x_%d', n)); grid on
end
xlabel('t')
legend('x_0 = (0.01, 0.01, 1)', 'x_0 = (-0.01, -0.01, -1)', ...
       'x_0 = (2, 2, 2)', 'x_0 = (-3, 1, 0)')

% diagrama de fases en 3D
figure
plot3(x0n(:,1), x0n(:,2), x0n(:,3), 'k^', 'MarkerSize', 8)
hold on
for k = 1:numel(sol)
    x = sol{k}{2};
    h = plot3(x(:,1), x(:,2), x(:,3));
    plot3(x(1,1), x(1,2), x(1,3), 'o', 'Color', h.Color)   % inicio, mismo color
end
xlabel('x_1'); ylabel('x_2'); zlabel('x_3'); grid on
title('Rössler (a = b = 0.1, c = 14): convergencia a los focos estables')

% Como x3 se hace enseguida muy pequeño, el diagrama se lee mejor
% proyectado en el plano (x1, x2)
figure
plot(x0n(:,1), x0n(:,2), 'k^', 'MarkerSize', 8)
hold on
for k = 1:numel(sol)
    x = sol{k}{2};
    h = plot(x(:,1), x(:,2));
    plot(x(1,1), x(1,2), 'o', 'Color', h.Color)
end
xlabel('x_1'); ylabel('x_2'); grid on
title('Diagrama de fases en el plano (x_1, x_2)')
% Las trayectorias que salen de cerca del origen (inestable) terminan, en
% espiral, cada una en uno de los focos estables. Como c = 14 es grande,
% x3 se hace enseguida muy pequeño (dinámica rápida del autovalor -14) y
% el movimiento ocurre casi en el plano (x1, x2). La parte real del par
% complejo es solo -0.05: la convergencia es lenta y hace falta simular
% hasta t = 300 para ver que las oscilaciones se apagan.

function dx = sistema(t, x, param)
a = param(1); b = param(2); c = param(3);
dx = [x(1) - x(1)*x(2) - x(3);
      x(1)^2 - a*x(2);
      b*x(1) - c*x(3)];
end
