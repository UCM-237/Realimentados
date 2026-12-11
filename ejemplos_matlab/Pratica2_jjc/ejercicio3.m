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
    E = double(eig(Je))
    D = vpa(charpoly(Je, s), 4)
end
% Origen: autovalores 0.993, -0.1, -13.99 -> PUNTO DE SILLA (inestable).
% (+-0.315, 0.993, +-0.0023): autovalores -0.05 +- 0.443j y -13.99 ->
% FOCOS ASINTÓTICAMENTE ESTABLES (espiral lenta, parte real pequeña).
% Con estos parámetros el sistema NO es caótico: las trayectorias que
% salen de cerca del origen acaban en uno de los dos focos.

% simulación
param = [0.1 0.1 14];
condiciones = [0.01 0.01 1; -0.01 -0.01 -1; 2 2 2; -3 1 0];
opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-9, 'MaxStep', 0.01);
sol = cell(size(condiciones, 1), 1);
for k = 1:size(condiciones, 1)
    [t, x] = ode45(@(t,x) sistema(t, x, param), [0 60], condiciones(k,:)', opts);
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
    plot3(x(:,1), x(:,2), x(:,3))
    plot3(x(1,1), x(1,2), x(1,3), 'o')
end
xlabel('x_1'); ylabel('x_2'); zlabel('x_3'); grid on
title('Rössler (a = b = 0.1, c = 14): convergencia a los focos estables')
% Las trayectorias que salen de cerca del origen (inestable) terminan, en
% espiral, cada una en uno de los focos estables. Como c = 14 es grande,
% x3 se hace enseguida muy pequeño (dinámica rápida del autovalor -14) y
% el movimiento ocurre casi en el plano (x1, x2). Para ver caos habría
% que cambiar los parámetros de forma que los focos dejen de ser estables.

function dx = sistema(t, x, param)
a = param(1); b = param(2); c = param(3);
dx = [x(1) - x(1)*x(2) - x(3);
      x(1)^2 - a*x(2);
      b*x(1) - c*x(3)];
end
