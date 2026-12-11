% Ejercicio 2: modelo de Volterra-Lotka modificado
%   dx1/dt = x1 - x1*x2 - mu*x1^2
%   dx2/dt = x1*x2 - x2 - tau*x2*dx1/dt
% Encontrar los puntos de equilibrio, linealizar en torno a aquel cuyas dos
% variables de estado son distintas de cero y mostrar cómo su estabilidad
% depende de mu y tau. Discutir la posibilidad de un ciclo límite.
clear; close all

syms x1 x2 s mu tau real

% sustituimos dx1/dt en la segunda ecuación
f1 = x1 - x1*x2 - mu*x1^2;
f = [f1;
     x1*x2 - x2 - tau*x2*f1];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = simplify(subs(J, [x1 x2], [x10(i) x20(i)]))
    D = collect(charpoly(Je, s), s)
end
% (0,0): autovalores +-1 -> punto de silla.
% (1/mu, 0) (solo presas): autovalores -1 y (1-mu)/mu -> silla si mu < 1.
% (1, 1-mu) (coexistencia): x2 > 0 exige mu < 1. Polinomio característico
%     s^2 + (mu - tau*(1-mu))*s + (1-mu)
% Routh-Hurwitz (grado 2: todos los coeficientes positivos):
%     1 - mu > 0               <=>  mu < 1
%     mu - tau*(1-mu) > 0      <=>  tau < mu/(1-mu)
% Con 0 < mu < 1 el punto de coexistencia es asintóticamente estable si
% tau < mu/(1-mu) e inestable si tau > mu/(1-mu). En la frontera los
% autovalores son imaginarios puros (+-j*sqrt(1-mu)) y al cruzarla se
% produce una bifurcación de Hopf: aparece un CICLO LÍMITE (las
% trayectorias siguen acotadas en el primer cuadrante y no pueden ir al
% equilibrio inestable; teorema de Poincaré-Bendixson).
Je = subs(J, [x1 x2], [1, 1-mu]);
traza = simplify(trace(Je))
dete = simplify(det(Je))
frontera = solve(traza == 0, tau)

% región de estabilidad en el plano (mu, tau) y los tres casos simulados
m = linspace(0, 0.75, 200);
figure
plot(m, m./(1 - m), 'k')
hold on
plot([0.5 0 0.1], [0.5 0 0.2], 'ro')
text(0.5, 0.3, 'estable')
text(0.1, 1.5, {'inestable', '(ciclo límite)'})
xlabel('\mu'); ylabel('\tau'); grid on
title('Frontera de estabilidad \tau = \mu/(1-\mu)')

% A partir de aquí mu y tau pasan a ser números.

% Caso 1: mu = 0.5, tau = 0.5 -> tau < mu/(1-mu) = 1: estable
mu = 0.5; tau = 0.5;
figure
hold on
for i = 1:5
    for j = 1:5
        [t, x] = ode45(@(t,x) sistema(t, x, mu, tau), [0 1000], [i; j]);
        plot(i, j, 'xr')
        plot(x(:,1), x(:,2))
    end
end
plot(0, 0, 'ko')
plot(1/mu, 0, 'kx')
plot(1, 1-mu, 'k^')
xlabel('x_1'); ylabel('x_2')
title('Caso 1: \mu = 0.5, \tau = 0.5 (estable)')
% todas las trayectorias convergen al punto de coexistencia (1, 0.5)

% Caso 2: mu = 0, tau = 0 -> Volterra-Lotka clásico (el sistema del
% ejercicio 1c): (1,1) es un centro, órbitas cerradas distintas para cada
% condición inicial, sin ciclo límite. El punto (1/mu,0) no existe.
mu = 0; tau = 0;
opts = odeset('RelTol', 1e-9, 'MaxStep', 1e-1);
figure
hold on
for i = 1:5
    for j = 1:5
        [t, x] = ode45(@(t,x) sistema(t, x, mu, tau), [0 1000], [i; j], opts);
        plot(i, j, 'xr')
        plot(x(:,1), x(:,2))
    end
end
plot(0, 0, 'ko')
plot(1, 1-mu, 'k^')
xlabel('x_1'); ylabel('x_2')
title('Caso 2: \mu = 0, \tau = 0 (centro)')

% Caso 3: mu = 0.1, tau = 0.2 -> tau > mu/(1-mu) = 0.11: el punto de
% coexistencia es un foco inestable. Una condición inicial por fuera y
% otra por dentro del ciclo límite.
mu = 0.1; tau = 0.2;
figure
hold on
x0 = [6; 8];
[t, x] = ode45(@(t,x) sistema(t, x, mu, tau), [0 1000], x0);
plot(x0(1), x0(2), 'xr')
plot(x(:,1), x(:,2), 'r')
x0 = [1; 3];
[t, x] = ode45(@(t,x) sistema(t, x, mu, tau), [0 1000], x0);
plot(x0(1), x0(2), 'xb')
plot(x(:,1), x(:,2), 'b')
plot(0, 0, 'ko')
plot(1/mu, 0, 'k*')
plot(1, 1-mu, 'k^')
xlabel('x_1'); ylabel('x_2')
title('Caso 3: \mu = 0.1, \tau = 0.2 (ciclo límite)')
% Las dos trayectorias acaban en la misma órbita cerrada: CICLO LÍMITE
% ESTABLE. A diferencia del caso 2, la amplitud final no depende de la
% condición inicial.
% Nota: con tau grande respecto a mu/(1-mu) el sistema es rígido y ode45
% puede tardar mucho; conviene probar con cautela.

function dx = sistema(t, x, mu, tau)
dx1 = x(1) - x(1)*x(2) - mu*x(1)^2;
dx = [dx1;
      x(1)*x(2) - x(2) - tau*x(2)*dx1];
end
