% Ejercicio 1b: puntos singulares, linealización y diagrama de fases
%   dx1/dt = x2 - x1*|x1|
%   dx2/dt = 1 - x1
clear; close all

syms x1 x2 s real

f = [x2 - x1*abs(x1);
     1 - x1];
% Aunque |x1| no es derivable en x1 = 0, el producto x1*|x1| sí lo es, y su
% derivada 2*|x1| es continua: el jacobiano existe en todo el plano.
% MATLAB la muestra sin simplificar, como abs(x1) + x1*sign(x1)
J = jacobian(f, [x1 x2])

[x10, x20] = solve(f, [x1 x2])

for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = eig(Je)
    D = charpoly(Je, s)
end
% Único equilibrio (1,1). Polinomio s^2 + 2s + 1 = (s+1)^2: autovalor
% real negativo doble. Je no es diagonalizable (un solo autovector), así
% que es un NODO IMPROPIO (degenerado) ESTABLE.

figure
hold on
for i = -1:0.5:3
    for j = -1:0.5:3
        [t, x] = ode45(@sistema, [0 50], [i; j]);
        plot(x(:,1), x(:,2))
    end
end
plot(1, 1, 'ko')
xlabel('x_1'); ylabel('x_2')
title('Ejercicio 1b: nodo estable en (1, 1)')

function dx = sistema(t, x)
dx = [x(2) - x(1)*abs(x(1));
      1 - x(1)];
end
