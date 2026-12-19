% Ejercicio 10: solución paramétrica de la ecuación de Lyapunov
% Buscamos la solución L de A'L + LA = -I para una matriz en forma
% compañera, A = [0 1; -b -a] (polinomio característico s^2 + a*s + b), y
% comprobamos que es definida positiva justo cuando A es estable.
clear; close all

syms a b real
syms L11 L12 L22 real

A = [0 1; -b -a];
L = [L11 L12; L12 L22];   % simétrica: 3 incógnitas
L*A + A'*L

% Igualamos a -I. Como L*A + A'*L es simétrica, salen 3 ecuaciones
% distintas (elementos (1,1), (1,2) y (2,2)) con 3 incógnitas:
%   -2b*L12 = -1,   L11 - a*L12 - b*L22 = 0,   2*L12 - 2a*L22 = -1.
% Es un sistema LINEAL: A es conocida y las incógnitas no se multiplican
% entre sí. Se podría escribir a mano en forma matricial y resolver con
% coef\ind; solve lo plantea y lo resuelve directamente:
S = solve(L*A + A'*L == -eye(2), [L11 L12 L22]);
L = subs(L, [L11 L12 L22], [S.L11 S.L12 S.L22])
simplify(L*A + A'*L)   % comprobación: debe dar -I

% L simétrica 2x2 es definida positiva <=> traza > 0 y det > 0
traza = factor(trace(L))
dl = factor(det(L))
auto = eig(L)   % se pueden calcular, pero la expresión es engorrosa: por eso usamos traza y det
% traza = (a^2 + (b+1)^2)/(2ab),  det = (a^2 + (b+1)^2)/(4a^2 b).
% Los numeradores son siempre positivos: det > 0 <=> b > 0, y entonces
% traza > 0 <=> a > 0. L es definida positiva si y solo si a > 0 y b > 0,
% que es la condición de Routh-Hurwitz para s^2 + a*s + b: A es Hurwitz si
% y solo si la ecuación de Lyapunov tiene solución definida positiva.

% con a = b = 1 (s^2 + s + 1) sale la P de los ejercicios 4, 6 y 9
subs(L, [a b], [1 1])
