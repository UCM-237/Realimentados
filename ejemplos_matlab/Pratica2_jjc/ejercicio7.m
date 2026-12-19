% Ejercicio 7: péndulo con rozamiento
%   dx1/dt = x2
%   dx2/dt = -sin(x1) - epsilon*x2,   epsilon > 0
% Dada la función candidata V = 1 - cos(x1) + x2^2/2, encontrar el mayor
% valor V0 de modo que la región conexa V < V0 sea un dominio de atracción
% del punto de equilibrio (0,0).
clear; close all

syms x1 x2 s real
syms epsilon positive

f = [x2;
     -sin(x1) - epsilon*x2];
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])
% MATLAB solo devuelve (0,0) (sympy devuelve también (pi,0)), pero hay
% infinitos equilibrios (k*pi, 0). Por la periodicidad, los de k par son
% como el origen (péndulo abajo) y los de k impar como (pi,0) (péndulo
% invertido); basta con estudiar estos dos.
for p = [0 pi]
    Je = subs(J, [x1 x2], [p 0])
    E = eig(Je)
    D = charpoly(Je, s)
end
% (0,0): s^2 + epsilon*s + 1 -> asintóticamente estable para epsilon > 0
%        (Routh-Hurwitz: todos los coeficientes positivos; foco si
%        epsilon < 2, nodo si epsilon > 2). Con un parámetro como epsilon
%        es más cómodo mirar los signos de los coeficientes del polinomio
%        característico que calcular los autovalores.
% (pi,0): s^2 + epsilon*s - 1, término independiente (= det Je) negativo:
%        autovalores reales de signo contrario -> PUNTO DE SILLA.

% función de Lyapunov: la energía del péndulo (potencial + cinética)
V = 1 - cos(x1) + x2^2/2;
Vdot = simplify(diff(V, x1)*f(1) + diff(V, x2)*f(2))
% Vdot = -epsilon*x2^2 es semidefinida negativa (se anula en todo el eje
% x2 = 0): hay que aplicar LaSalle. V >= 0 en todo el plano y solo se
% anula en los equilibrios estables (2k*pi, 0). En las sillas vale
V0 = subs(V, [x1 x2], [pi 0])
% V0 = 2, la energía del péndulo invertido.

% Diagrama de fases (epsilon = 0.2): varios equilibrios estables
figure
hold on
for i = -4:0.5:4
    for j = -4:0.5:4
        [t, x] = ode45(@(t,x) sistema(t, x, 0.2), [0 50], [i; j]);
        plot(x(:,1), x(:,2))
    end
end
k = -3:3;
plot(2*k*pi, zeros(size(k)), 'go', 'MarkerSize', 8)
plot((2*k(1:end-1) + 1)*pi, zeros(1, length(k) - 1), 'rs', 'MarkerSize', 8)
xlabel('x_1'); ylabel('x_2')
title('Diagrama de fases (\epsilon = 0.2): varios equilibrios estables')

% LaSalle con varios equilibrios. Teorema: si Omega es compacto y
% positivamente invariante (toda solución que empieza en Omega permanece
% en Omega para todo t >= 0) y Vdot <= 0 en Omega, toda trayectoria que
% empieza en Omega tiende al mayor conjunto invariante M contenido en
% E = {Vdot = 0}. No pide V > 0.
% - {V <= c} es positivamente invariante porque Vdot <= 0 en todo el plano.
% - Es compacto si vemos x1 como un ángulo (espacio de estados = cilindro).
% - E es el eje x2 = 0; si x2 = 0 permanentemente, sin(x1) = 0, así que M
%   es el conjunto de TODOS los equilibrios (k*pi, 0).
% Toda trayectoria converge a algún equilibrio. ¿Cuáles acaban en una
% silla? Además de la que empieza en ella, solo las que empiezan sobre dos
% curvas que desembocan en la silla (su VARIEDAD ESTABLE): las condiciones
% iniciales con la energía justa para que el péndulo llegue a la posición
% invertida y se quede allí. Son curvas, sin área, y cualquier
% perturbación saca de ellas: por eso CASI TODAS las trayectorias acaban
% en un equilibrio estable (2k*pi, 0). Esas curvas son las fronteras entre
% colores de la figura de regiones de atracción de más abajo.
% LaSalle no dice en cuál: depende de la condición inicial.

% Aquí aparece el cuidado que comentamos en el ejercicio 4. V no es
% cuadrática, y {V < c} no es una sola elipse: tiene un trozo alrededor de
% cada pozo (2k*pi, 0) y, para c > 2, deja de estar acotado. Quedarnos con
% la componente que contiene al origen (|x1| < pi) cumple el papel de la
% bola B_r de la demostración: garantiza que trabajamos con un conjunto
% acotado alrededor del origen.
% Estimación de la región de atracción del origen con {V <= c}, componente
% que contiene al origen:
% - c < 2: acotada (|x1| < pi) e invariante; en ella Vdot = 0 obliga a
%   x2 = 0 y sin(x1) = 0 => x1 = 0. Toda trayectoria converge al origen.
% - c = 2: el nivel pasa por las sillas (+-pi, 0).
% - c > 2: contiene las sillas y se une con los pozos vecinos.
% Por tanto V0 = 2 y la estimación es
%   V < 2, |x1| < pi  <=>  |x2| < 2*cos(x1/2)
% (un "ojo" entre las dos sillas: el péndulo no tiene energía para pasar
% por la posición invertida).
% Una estimación más sencilla: el círculo de radio 2, el mayor centrado en
% el origen contenido en V <= 2 (sobre él V vale como máximo 2, en (0,+-2),
% donde toca al ojo):
% es una estimación VÁLIDA pero conservadora. A diferencia del
% ejercicio 6, aquí el círculo sí cabe en un conjunto de nivel de V.
x1o = linspace(-pi, pi, 400);
theta = linspace(0, 2*pi, 200);
figure
hold on
for i = -4:0.5:4
    for j = -4:0.5:4
        [t, x] = ode45(@(t,x) sistema(t, x, 0.2), [0 50], [i; j]);
        plot(x(:,1), x(:,2))
    end
end
h1 = plot(x1o, 2*cos(x1o/2), 'k', 'LineWidth', 2.5);
plot(x1o, -2*cos(x1o/2), 'k', 'LineWidth', 2.5)
h2 = plot(2*cos(theta), 2*sin(theta), 'r--', 'LineWidth', 2);
h3 = plot(0, 0, 'go', 'MarkerSize', 8);
h4 = plot([-pi pi], [0 0], 'rs', 'MarkerSize', 8);
axis([-8 8 -4.5 4.5]); axis equal
xlabel('x_1'); ylabel('x_2')
title('Diagrama de fases y estimación de la región de atracción (\epsilon = 0.2)')
legend([h1 h2 h3 h4], {'V = 2: |x_2| = 2cos(x_1/2)', 'círculo de radio 2', ...
    'origen (estable)', 'sillas (\pm\pi, 0)'}, 'Location', 'northwest')

% Comparación con las regiones de atracción reales: coloreamos cada
% condición inicial según el pozo (2k*pi, 0) al que converge. Cada
% simulación se detiene en cuanto V < 2 (evento terminal): a partir de ahí
% la trayectoria ya no puede salir del pozo en el que está.
energia = @(x1, x2) 1 - cos(x1) + x2.^2/2;
opts = odeset('Events', @(t,x) atrapada(t, x, energia));
eps0 = 0.2;
x1g = linspace(-3*pi, 3*pi, 241);
x2g = linspace(-4, 4, 101);
destino = zeros(length(x2g), length(x1g));
for a = 1:length(x1g)
    for b = 1:length(x2g)
        if energia(x1g(a), x2g(b)) < 2
            x1f = x1g(a);                      % ya empieza atrapada
        else
            [t, x] = ode45(@(t,x) sistema(t, x, eps0), [0 200], [x1g(a); x2g(b)], opts);
            x1f = x(end, 1);
        end
        destino(b, a) = round(x1f/(2*pi));     % pozo final: x1 -> 2*k*pi
    end
end
kmax = max(abs(destino(:)));
figure
contourf(x1g, x2g, destino, (-kmax:kmax + 1) - 0.5, 'LineStyle', 'none')
colormap(lines(2*kmax + 1)); cb = colorbar; cb.Label.String = 'pozo final k: converge a (2k\pi, 0)';
hold on
plot(x1o, 2*cos(x1o/2), 'k', 'LineWidth', 2.5)
plot(x1o, -2*cos(x1o/2), 'k', 'LineWidth', 2.5)
plot(2*cos(theta), 2*sin(theta), 'r--', 'LineWidth', 2)
plot(2*(-1:1)*pi, [0 0 0], 'go', 'MarkerSize', 8)
plot([-3 -1 1 3]*pi, [0 0 0 0], 'rs', 'MarkerSize', 8)
axis equal
xlabel('x_1'); ylabel('x_2')
title('Región de atracción de cada equilibrio estable por simulación, \epsilon = 0.2')
% Cada color es la región de atracción de un equilibrio estable. La del
% origen (k = 0) contiene al ojo V < 2, como garantiza la teoría, y es
% bastante mayor: las franjas inclinadas son trayectorias que pasan por
% encima de la posición invertida y quedan atrapadas después. Lyapunov
% con la energía solo certifica las que nunca alcanzan V = 2.
% Con menos rozamiento las bandas se estrechan; con epsilon = 0 la
% energía se conserva y el ojo es la zona de oscilaciones periódicas.

% Efecto del rozamiento: la estimación (x2(0) < 2 desde x1 = 0) no depende
% de epsilon, la región real sí. Buscamos por bisección la mayor x2(0),
% desde x1 = 0, con la que la trayectoria acaba en el origen.
eps_v = linspace(0.01, 3, 30);
x20_v = zeros(size(eps_v));
opts2 = odeset(opts, 'RelTol', 1e-8, 'AbsTol', 1e-10);
for n = 1:length(eps_v)
    acaba = @(x20) acaba_en_origen(x20, eps_v(n), energia, opts2);
    lo = 2; hi = 4;
    while acaba(hi)          % buscamos una velocidad que ya no acabe en el origen
        hi = 1.5*hi;
    end
    for it = 1:25            % bisección
        m = (lo + hi)/2;
        if acaba(m), lo = m; else, hi = m; end
    end
    x20_v(n) = lo;
end
figure
plot(eps_v, x20_v, 'o-')
hold on
yline(2, 'k', 'LineWidth', 2);
xlabel('\epsilon'); ylabel('x_2(0) máximo desde x_1 = 0'); grid on
legend('región real: x_2(0) máximo que converge al origen', ...
       'estimación de Lyapunov V < 2: x_2(0) < 2', 'Location', 'northwest')
title('Región de atracción del origen sobre el eje x_2 en función del rozamiento')
% Cuando epsilon -> 0 el valor real tiende a 2 (borde del ojo). Al crecer
% epsilon el valor real crece y la estimación de Lyapunov, fija en 2, es
% cada vez más conservadora: V no tiene en cuenta el rozamiento.

function dx = sistema(t, x, epsilon)
dx = [x(2);
      -sin(x(1)) - epsilon*x(2)];
end

function [valor, terminal, direccion] = atrapada(t, x, energia)
% evento: la energía baja de 2 (la trayectoria queda atrapada en un pozo)
valor = energia(x(1), x(2)) - 2;
terminal = 1;
direccion = -1;
end

function sale = acaba_en_origen(x20, epsilon, energia, opts)
% true si la trayectoria que sale de (0, x20) converge al origen
if energia(0, x20) < 2
    sale = true;
    return
end
[t, x] = ode45(@(t,x) sistema(t, x, epsilon), [0 1000], [0; x20], opts);
sale = round(x(end, 1)/(2*pi)) == 0;
end
