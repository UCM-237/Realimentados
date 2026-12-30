%ejercicio 1. examen de febrero de 2017
A = [-0.2 -1; 1 0]
B = [1;0]
C = [0.5 1]
D = 0

%Diseñamos un controlador optimo, empleando Q y R
Q = eye(2)
R = 1
%Comprobamos que es controlable
rango = rank(ctrb(A,B))
%Calculamos las ganancias para la realimentación de estados
[Kop,S,E] = lqr(A,B,Q,R)

%A continuacion diseñamos el observador, para construirlo nos fijamos
%en los valores de E =[-0.6835 + 0.9732i; -0.6835 - 0.9732i]
%(autovalores del sistema de realimentacion de estados 
%para hacer que los autovalores del observador esten mas a la izquierda
%(polos mas rapidos).

%Empezamos por comporobar si el sistema es observable
r =rank(obsv(A,C))

%usamos acker para poner los polos del observador,
L = acker(A',C',[-10,-10]')' %mas o menos rapiditos

% par usar control integral,lo podemos anadir directamente, poniendo el
% polo donde queramos. para preservar los que hemos calculado antes, usamos
% Acker, respentado los otros dos polos
%calculamos el sistema ampliado con el control integral,

Aa = [A zeros(size(A,1),1);C 0]
Ba = [B;0]
K = acker(Aa,Ba,[E' -2])
%Esto mueve las ganancias pero no los polos...

%construimos ahora el sistema completo incluyendo, realimentación de
%estados, observadores, etc, etc,

Acl = [A, -B*K(1:2), -B*K(1,3); L*C, A-B*K(1:2)-L*C, -B*K(1,3); C zeros(1,3)]
%No hay alimentación ff
F = 0
Bcl = [B*F;B*F;-1] 
Ccl = [C zeros(1,3)]

% luego el sistema completo,
syscl = ss(Acl,Bcl,Ccl,0)
Gcl = tf(syscl)
step(Gcl)

%%%%%%% Tambien podemos ajustar el ki empleando rltool, para hacerlo asi
%%%%%%% debemos construir el sistema realimentado y observado en lazo
%%%%%%% abierto....

Aamp = [A, -B*Kop; L*C, A-B*Kop-L*C]
Bamp = [B;B]
Camp = [C 0 0]

%Calculamos la función de transferencia

sysamp = ss(Aamp,Bamp,Camp,0)
tfamp = tf(sysamp)
integ= tf(1,[1 0])
Gol = integ*tfamp
rltool(Gol)
%La ki Elegida antes era bastante güena...
%Empleamos esa misma ki para estudiar la estabilidad del sistema con bode.

bode(Gol)




 
