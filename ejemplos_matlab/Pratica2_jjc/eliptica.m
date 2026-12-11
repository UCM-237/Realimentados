% Sistema con un ciclo límite elíptico
%   dx1/dt = mu1*x2
%   dx2/dt = -mu2*x1 - x2*(x1^2 + 4*x2^2 - 4)
clear; close all

% ¿Cuándo es el ciclo límite exactamente una elipse? Probamos con la
% "energía" del oscilador lineal, W = mu2*x1^2 + mu1*x2^2
syms x1 x2 real
syms mu1 mu2 positive
f = [mu1*x2;
     -mu2*x1 - x2*(x1^2 + 4*x2^2 - 4)];
W = mu2*x1^2 + mu1*x2^2;
Wdot = simplify(diff(W, x1)*f(1) + diff(W, x2)*f(2))
% Wdot = -2*mu1*x2^2*(x1^2 + 4*x2^2 - 4): W crece dentro de la elipse
% x1^2 + 4*x2^2 = 4 y decrece fuera. Si mu1 = 4*mu2, W = mu2*(x1^2 + 4*x2^2)
% y esa elipse es un conjunto de nivel de W: es invariante y atrae a las
% trayectorias por dentro y por fuera, así que el ciclo límite es
% EXACTAMENTE la elipse. Con otros valores (p. ej. mu = [2 1]) también hay
% un ciclo límite estable, pero no coincide con la elipse.

theta = linspace(0, 2*pi, 200);
casos = {[2 1], [4 1]};
figure
for k = 1:2
    mu = casos{k};
    subplot(1, 2, k)
    hold on
    for i = -2:2
        for j = -2:2
            [t, x] = ode45(@(t,x) sistema(t, x, mu), [0 10], [i; j]);
            plot(x(:,1), x(:,2))
            plot(i, j, 'o')
        end
    end
    plot(2*cos(theta), sin(theta), 'k--', 'LineWidth', 2)
    axis equal
    xlabel('x_1'); ylabel('x_2')
    title(sprintf('\\mu = [%g %g] (discontinua: x_1^2 + 4x_2^2 = 4)', mu))
end

function dx = sistema(t, x, mu)
dx = [mu(1)*x(2);
      -mu(2)*x(1) - x(2)*(x(1)^2 + 4*x(2)^2 - 4)];
end
