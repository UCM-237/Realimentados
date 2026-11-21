%% Solución – Primer parcial de Sistemas Dinámicos y Realimentación 2026/27
% Tríptico de Flanes Funámbulos (MF&H). Estado x = [x1 x2 x3 v1 v2 v3]', entradas u = [u1 u2 u3]'.
% Modelo: xdot = A x + B u + f
clear; close all; clc
k0 = 1; k = 2; a = 6; mu = 0.4;
Km = [k0+k, -k, 0; -k, 2*k-a, -k; 0, -k, k0+k];
A = [zeros(3), eye(3); -Km, -mu*eye(3)];
B = [zeros(3); eye(3)];
f = [0 0 0 0.2 -0.4 0.2]';              % escora
C = [1 0 0 0 0 0; 0 0 1 0 0 0];         % sensores en los flanes laterales
x0 = [1 0.5 1 0 0 0]';

%% 1. Estabilidad en lazo abierto
lam = eig(A)
t = linspace(0,3,1000);
X = integrar(A, zeros(6,1), x0, t);
figure; plot(t, X(:,1:3)); grid on; legend('x_1','x_2','x_3')
xlabel('t'); title('Lazo abierto, f = 0, u = 0')
% Hay un autovalor real positivo (~1.62): el sistema es inestable (modo simétrico).

%% 2. Controlabilidad y test PBH
fprintf('rango ctrb (u1,u2,u3) = %d de 6\n', rank(ctrb(A,B)))
cols = {1, 2};  nombres = {'solo u1', 'solo u2'};
for q = 1:2
    Bq = B(:, cols{q});
    fprintf('--- %s: rango ctrb = %d\n', nombres{q}, rank(ctrb(A,Bq)))
    for i = 1:6
        r = rank([lam(i)*eye(6) - A, Bq], 1e-9);
        fprintf('  lambda = %s   rango = %d\n', num2str(lam(i),3), r)
    end
end
% Solo u2: pierde rango en -0.2 +- 1.72j (modo antisimétrico, estable) => no controlable,
% pero sí estabilizable.

%% 3. LQR con rho = 0.01, 1, 100
Q = eye(6);  rhos = [0.01 1 100];  Kr = cell(1,3);
t = linspace(0,10,2001);
figure
for j = 1:3
    [Kr{j}, P, E] = lqr(A, B, Q, rhos(j)*eye(3));
    fprintf('rho = %g: max Re(lambda) = %.3f, min eig(P) = %.4f\n', rhos(j), max(real(E)), min(eig(P)))
    X = integrar(A-B*Kr{j}, zeros(6,1), x0, t);
    U = -(Kr{j}*X')';
    subplot(2,3,j);   plot(t, X(:,1:3)); grid on; title(sprintf('\\rho = %g: posiciones', rhos(j)))
    subplot(2,3,3+j); plot(t, U); hold on; yline(8,'k--'); yline(-8,'k--'); grid on
    title(sprintf('esfuerzo (max|u| = %.2f)', max(abs(U(:))))); xlabel('t')
end
% rho pequeño: respuesta rápida pero esfuerzo > 8 (saturaría). Se elige rho = 1.

%% 4. Observabilidad y control por realimentación de estados estimados
fprintf('rango obsv (laterales) = %d, (solo central) = %d\n', rank(obsv(A,C)), rank(obsv(A,[0 1 0 0 0 0])))
Kx = Kr{2};
L = lqr(A', C', 10*eye(6), eye(2))';
xhat0 = [x0(1); 0; x0(3); zeros(3,1)];
Acl = [A, -B*Kx; L*C, A-B*Kx-L*C];
t = linspace(0,20,4001);
Z = integrar(Acl, zeros(12,1), [x0; xhat0], t);
figure
subplot(1,3,1); plot(t, Z(:,1:3));     grid on; title('posiciones reales')
subplot(1,3,2); plot(t, Z(:,7:9),'--'); grid on; title('posiciones estimadas')
subplot(1,3,3); plot(t, Z(:,1:6)-Z(:,7:12)); grid on; title('error de estimación')

%% 5. Escora + control integral
yref = [0.5; 0; -0.5];
Cpos = [eye(3), zeros(3)];
% 5a) Sin integral, con escora
t = linspace(0,30,3001);
Bf = [eye(6); eye(6)];  % la escora conocida entra tambien en el observador
Z = integrar(Acl, Bf*f, [x0; xhat0], t);
disp('Posición final con escora (sin integral):'); disp(Z(end,1:3))

% 5b) Integral de las tres posiciones usando el estado estimado
Aa = [A, zeros(6,3); Cpos, zeros(3)];  Ba = [B; zeros(3,3)];
fprintf('rango ctrb ampliado = %d de 9\n', rank(ctrb(Aa,Ba)))
Ka = lqr(Aa, Ba, blkdiag(eye(6), 10*eye(3)), eye(3));
Kxa = Ka(:,1:6);  Kw = Ka(:,7:9);
Aci = [A,       -B*Kxa,          -B*Kw;
       L*C, A-B*Kxa-L*C,         -B*Kw;
       zeros(3,6), Cpos,         zeros(3)];
Bci = [eye(6), zeros(6,3);
       eye(6), zeros(6,3);
       zeros(3,6), -eye(3)];
Z = integrar(Aci, Bci*[f; yref], [x0; xhat0; zeros(3,1)], t);
U5 = -(Kxa*Z(:,7:12)' + Kw*Z(:,13:15)')';
figure
subplot(1,3,1); plot(t, Z(:,1:3)); grid on
yline(0.5,':'); yline(0,':'); yline(-0.5,':'); title('posiciones (referencias: 0.5, 0, -0.5)')
subplot(1,3,2); plot(t, U5); grid on; title('esfuerzo u(t)')
subplot(1,3,3); plot(t, Z(:,1:6)-Z(:,7:12)); grid on; title('error de estimación')
disp('Posiciones finales:'); disp(Z(end,1:3))
fprintf('Máximo |u_i|: %.3f\n', max(abs(U5(:))))
% La posición central se integra a partir de su estimación; no se mide directamente.

%% 6. Control integral por asignación de polos
% Se conservan los polos LQR de los estados (rho = 1) y se añaden tres
% polos integrales a 1.5 veces el polo LQR con menor parte real.
pLQR = eig(A - B*Kx);
pInt = 0.5*min(real(pLQR));
pDeseados = [pLQR; repmat(pInt,3,1)];
Kplace = place(Aa, Ba, pDeseados);
KxPlace = Kplace(:,1:6);  KwPlace = Kplace(:,7:9);
fprintf('Polos integrales asignados: %.4f, %.4f, %.4f\n', pInt, pInt, pInt)
disp('Autovalores del sistema ampliado con place:')
disp(sort(eig(Aa - Ba*Kplace)).')

% Estado total [x; xhat; w]; el observador conoce f e integra las posiciones estimadas.
AciPlace = [A,   -B*KxPlace,          -B*KwPlace;
            L*C, A-B*KxPlace-L*C,     -B*KwPlace;
            zeros(3,6), Cpos,          zeros(3)];
Bci = [eye(6), zeros(6,3);
       eye(6), zeros(6,3);
       zeros(3,6), -eye(3)];
Zplace = integrar(AciPlace, Bci*[f; yref], ...
                  [x0; xhat0; zeros(3,1)], t);
Uplace = -(KxPlace*Zplace(:,7:12)' + KwPlace*Zplace(:,13:15)')';
figure
subplot(1,3,1); plot(t, Zplace(:,1:3)); grid on
yline(0.5,':'); yline(0,':'); yline(-0.5,':'); title('posiciones con place')
subplot(1,3,2); plot(t, Uplace); grid on; title('esfuerzo u(t)')
subplot(1,3,3); plot(t, Zplace(:,1:6)-Zplace(:,7:12)); grid on
title('error de estimacion')
disp('Posiciones finales con place:'); disp(Zplace(end,1:3))
fprintf('Error final de estimacion: %.3g\n', ...
        max(abs(Zplace(end,1:6)-Zplace(end,7:12))))
fprintf('Máximo |u_i|: %.3f\n', max(abs(Uplace(:))))

function X = integrar(M, b, x0, t)
% Integra xdot = M*x + b y devuelve los estados en los tiempos solicitados.
opciones = odeset('RelTol', 1e-9, 'AbsTol', 1e-11);
[~, X] = ode45(@(tau, x) derivada_estados(tau, x, M, b), t, x0, opciones);
end

function dx = derivada_estados(~, x, M, b)
dx = M*x + b;
end
