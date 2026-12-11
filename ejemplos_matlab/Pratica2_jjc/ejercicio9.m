% Ejercicio 9: estabilidad y dominio de atracción
%   dx1/dt = x2
%   dx2/dt = -x1 - x2 + x1*x2
% a) Linealizar el sistema en torno al punto de equilibrio y estudiar su
%    estabilidad.
% b) Empleando V = 3/2*x1^2 + x1*x2 + x2^2 como función candidata de
%    Lyapunov, estudiar la estabilidad del punto de equilibrio y su
%    dominio de atracción.
% (Es el ejemplo del apéndice de cálculo simbólico del manual.)
clear; close all

% creamos unas variables simbólicas; 'real' no es una variable, sino que
% define x1, x2 y s como variables reales
syms x1 x2 s real

% definimos las ecuaciones del sistema
f = [x2;
     -x1 - x2 + x1*x2];
% solve obtiene las soluciones de f(x1,x2) = (0,0), es decir, los puntos
% de equilibrio del sistema
[x10, x20] = solve(f, [x1 x2])

% calculamos el Jacobiano
J = jacobian(f, [x1 x2])

% a) en cada punto de equilibrio (aquí solo el origen) obtenemos la matriz
% del sistema linealizado, sus autovalores y su polinomio característico.
% Cuando el sistema depende de parámetros suele ser más fácil estudiar la
% estabilidad aplicando Routh-Hurwitz a los coeficientes del polinomio
% característico que calcular los autovalores.
for i = 1:length(x10)
    Je = subs(J, [x1 x2], [x10(i) x20(i)])
    E = double(eig(Je))
    D = charpoly(Je, s)
end
% s^2 + s + 1: todos los coeficientes positivos, autovalores
% -1/2 +- j*sqrt(3)/2 -> FOCO ASINTÓTICAMENTE ESTABLE (punto hiperbólico,
% vale también para el sistema no lineal).

% b) la V del enunciado es la solución de la ecuación de Lyapunov
% A'P + PA = -I para el sistema linealizado (la misma A que en los
% ejercicios 4 y 6). lyap(A,Q) resuelve AX + XA' + Q = 0: pasamos A'.
A = double(subs(J, [x1 x2], [0 0]));
P = lyap(A', eye(2))
V = expand([x1 x2]*P*[x1; x2])
% derivada de Lyapunov: dV/dt = dV/dx1*f1 + dV/dx2*f2
Vdot = expand(diff(V, x1)*f(1) + diff(V, x2)*f(2))
% Cerca del origen domina la parte cuadrática de Vdot, -(x1^2 + x2^2),
% definida negativa (como corresponde a Q = I): el origen es
% ASINTÓTICAMENTE ESTABLE. Los términos cúbicos, x1^2*x2 + 2*x1*x2^2,
% vienen de la no linealidad x1*x2 y hacen Vdot > 0 lejos del origen: con
% esta V no se puede asegurar estabilidad global.
%
% Estudiar si Vdot cumple las condiciones del teorema, o encontrar el
% dominio de atracción, no lo puede hacer MATLAB por nosotros: hay que usar
% la cabeza ;) En este caso, usar la cabeza es agrupar bien los términos:
%   Vdot = x1^2*(x2 - 1) + x2^2*(2*x1 - 1)
% x1^2 y x2^2 son >= 0, así que el signo lo deciden los paréntesis:
%   x1^2*(x2 - 1) <= 0 si x2 < 1;   x2^2*(2*x1 - 1) <= 0 si x1 < 1/2.
% En D = {x1 < 1/2, x2 < 1} los dos términos son <= 0 y solo se anulan a
% la vez en el origen: Vdot < 0 en D salvo en el origen. (Es suficiente,
% no necesario: Vdot también puede ser negativa fuera de D.)
%
% Dominio de atracción: como en el ejercicio 6, D no es por sí misma un
% dominio de atracción; hay que quedarse con el mayor conjunto de nivel
% V < c contenido en D, el menor de los mínimos de V sobre las dos rectas.
V_a = subs(V, x1, 1/2);     % recta x1 = 1/2
V_b = subs(V, x2, 1);       % recta x2 = 1
c_a = subs(V_a, x2, solve(diff(V_a, x2), x2))
c_b = subs(V_b, x1, solve(diff(V_b, x1), x1))
c_D = min(double([c_a c_b]))
% c = 5/16: la elipse V < 5/16 es tangente a x1 = 1/2 en (1/2, -1/4).
%
% Pero D es solo una parte de la región donde Vdot < 0. Usando TODA la
% región (mínimo de V donde Vdot > 0 en una malla) sale una elipse mayor:
Vf = matlabFunction(V, 'Vars', [x1 x2]);
Vdotf = matlabFunction(Vdot, 'Vars', [x1 x2]);
[X1, X2] = meshgrid(linspace(-3, 3, 601));
Vg = Vf(X1, X2);
Vdotg = Vdotf(X1, X2);
c = min(Vg(Vdotg > 0))
% c ~ 1.48 (algo menos, por ser un cálculo en malla), frente a 5/16 con D.
% Misma moraleja que en el ejercicio 6: conviene usar TODA la región donde
% Vdot < 0, no un trozo más cómodo de describir.

% Diagrama de fases. ode45 avisa porque hay soluciones que divergen (en
% tiempo finito); desactivamos los avisos mientras simulamos.
warning('off')
figure
hold on
for i = -3:0.5:3
    for j = -3:0.2:3
        [t, x] = ode45(@sistema, [0 10], [i; j]);
        plot(x(:,1), x(:,2))
        plot(i, j, 'or')
    end
end
warning('on')
fill([-5 1/2 1/2 -5], [-5 -5 1 1], [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none')
contour(X1, X2, Vg, [c_D c_D], 'b', 'LineWidth', 2)
contour(X1, X2, Vg, [c c], 'k', 'LineWidth', 2)
contour(X1, X2, Vdotg, [0 0], 'r--')
axis([-5 5 -5 5]); axis square
xlabel('x_1'); ylabel('x_2')
title('Ejercicio 9: D (gris), V < 5/16 (azul), V < c (negro), dV/dt = 0 (rojo)')
% La elipse azul es tangente a x1 = 1/2 y la negra a la curva Vdot = 0;
% todas las trayectorias que empiezan en ellas van al origen. La región de
% atracción real es mucho mayor (las trayectorias que divergen empiezan en
% la parte derecha): la estimación de Lyapunov es válida pero conservadora.

% función f para emplear con ode45
function dx = sistema(t, x)
dx = [x(2);
      -x(1) - x(2) + x(1)*x(2)];
end
