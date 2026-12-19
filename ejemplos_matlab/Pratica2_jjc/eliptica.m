% Sistema con un ciclo límite elíptico
%   dx1/dt = mu1*x2
%   dx2/dt = -mu2*x1 - x2*(x1^2 + 4*x2^2 - 4),   mu1, mu2 > 0
% a) Demostrar que, si mu1 = 4*mu2, la elipse x1^2 + 4*x2^2 = 4 es un ciclo
%    límite que atrae a todas las trayectorias salvo el origen.
% b) Comparar, simulando, con un caso en que mu1 ~= 4*mu2, p. ej. mu = (2,1).
clear; close all

% Idea: una función de tipo Lyapunov para una CURVA, no para un punto.
% El único equilibrio es el origen; su linealización tiene polinomio
% s^2 - 4s + mu1*mu2, con un coeficiente negativo: es INESTABLE
% (Routh-Hurwitz). Las trayectorias se alejan de él y acaban en un ciclo
% límite. ¿Cuándo es ese ciclo exactamente la elipse x1^2 + 4*x2^2 = 4?
% Usamos una función de Lyapunov de forma distinta a los ejercicios
% anteriores: allí V servía para ver que las trayectorias se acercan a un
% punto; aquí, para ver si se acercan a una curva. El signo de la derivada
% a lo largo de las trayectorias dice hacia dónde se mueven.
% Elegimos W = mu2*x1^2 + mu1*x2^2: sin el término no lineal, el sistema es
% el oscilador lineal dx1/dt = mu1*x2, dx2/dt = -mu2*x1, para el que W se
% conserva (su "energía"; sus trayectorias son las elipses W = cte). El
% término -x2*(x1^2 + 4*x2^2 - 4) actúa como un rozamiento que unas veces
% quita energía y otras la añade.
syms x1 x2 real
syms mu1 mu2 positive
f = [mu1*x2;
     -mu2*x1 - x2*(x1^2 + 4*x2^2 - 4)];
W = mu2*x1^2 + mu1*x2^2;
Wdot = simplify(diff(W, x1)*f(1) + diff(W, x2)*f(2))
% Wdot = -2*mu1*x2^2*(x1^2 + 4*x2^2 - 4). El signo lo decide el paréntesis:
% - DENTRO de la elipse: Wdot >= 0, el "rozamiento" mete energía, W crece y
%   las trayectorias se alejan del origen.
% - FUERA de la elipse: Wdot <= 0, quita energía, W decrece y las
%   trayectorias se acercan.
% - SOBRE la elipse: Wdot = 0.
% (Wdot también se anula en x2 = 0, pero las trayectorias solo lo cruzan:
% allí dx2/dt = -mu2*x1 ~= 0 salvo en el origen; es el argumento de LaSalle
% de los ejercicios 5 y 7.)
% Caso mu1 = 4*mu2: W = mu2*(x1^2 + 4*x2^2), sus conjuntos de nivel son
% elipses con la misma forma, y la elipse es el nivel W = 4*mu2. Por dentro
% W crece (elipses cada vez mayores), por fuera decrece, y sobre ella no
% cambia: el ciclo límite es EXACTAMENTE la elipse y atrae a todas las
% trayectorias salvo el origen.
% Caso mu1 ~= 4*mu2 (p. ej. mu = [2 1]): los conjuntos de nivel de W tienen
% otra forma y cada uno corta a la elipse (una parte dentro, donde W crece,
% y otra fuera, donde decrece): el razonamiento ya no sirve. La simulación
% muestra que sigue habiendo un ciclo límite estable, pero no coincide con
% la elipse.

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
