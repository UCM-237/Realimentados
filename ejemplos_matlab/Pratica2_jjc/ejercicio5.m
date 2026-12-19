% Ejercicio 5: estabilidad asintótica global (Barbashin-Krasovskii-LaSalle)
%   dx1/dt = x2
%   dx2/dt = -x1^3 - gamma*x2,   gamma > 0
% Demostrar la estabilidad asintótica global usando
% V = x1^4/4 + x2^2/2 como función candidata de Lyapunov.
clear; close all

syms x1 x2 s real
syms gamma positive

f = [x2;
     -x1^3 - gamma*x2];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = eig(Je)
    D = charpoly(Je, s)
end
% Único equilibrio, el origen. Polinomio s^2 + gamma*s, autovalores 0 y
% -gamma. Con un AUTOVALOR NULO la linealización no permite concluir nada
% sobre la estabilidad del origen: recurrimos a Lyapunov.

% V es la energía: potencial x1^4/4 más cinética x2^2/2
V = x1^4/4 + x2^2/2;
Vdot = simplify(diff(V, x1)*f(1) + diff(V, x2)*f(2))
% V es definida positiva y radialmente no acotada.
% Vdot = -gamma*x2^2 <= 0 es solo SEMIDEFINIDA negativa (se anula en todo
% el eje x2 = 0): Lyapunov solo da estabilidad.
% Barbashin-Krasovskii (LaSalle): en S = {Vdot = 0} = {x2 = 0}, si una
% solución se queda en S, x2 = 0 => dx2/dt = 0 => -x1^3 = 0 => x1 = 0.
% La única solución que permanece en S es x = 0. Como V es radialmente no
% acotada, el origen es GLOBALMENTE ASINTÓTICAMENTE ESTABLE para gamma > 0.

% comprobación por simulación (gamma = 1). La convergencia es lenta cerca
% del origen porque -x1^3 es muy débil para x1 pequeño.
figure
hold on
for i = -3:3
    for j = -3:3
        [t, x] = ode45(@(t,x) sistema(t, x, 1), [0 50], [i; j]);
        plot(x(:,1), x(:,2))
        plot(i, j, 'or')
    end
end
plot(0, 0, 'ko')
axis([-6 6 -6 6]); axis square; grid on
xlabel('x_1'); ylabel('x_2')
title('Ejercicio 5 (\gamma = 1)')

function dx = sistema(t, x, gamma)
dx = [x(2);
      -x(1)^3 - gamma*x(2)];
end
