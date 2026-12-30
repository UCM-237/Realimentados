%Control de posicion, por realimentacion de variables de estado del motor 
%de la practica anterior

clear all
close all
% 1 Definimos todas las constantes del motor
KA = 5; %ganancia del variador
R = 1; %resistencia bobina motor
R0 = 10; %resistencia fuente
L = 3; %inductancia de la bobina del motor
a = 4; %numero de máquina
J = 2; % momento de inercia del rotor
mu = 0.5; %coeficiente rozamiento del rotor

%construimos las matrices de estados...
% x1 = Posicion angular del motor
% x2 = velocidad angular 
% x3 = intensidad en el bobinado

A = [0 1 0
    0 -mu/J a/J
    0 -a/L -(R+R0)/L];
B = [0 
    0 
    KA/L];%la unica entrada es la corriente electrica no hay par de carga
C = [1 0 0]; %Unica salida el la posicion del rotor
D = 0;
motor = ss(A,B,C,D);

%Lo primero es comprobar si el sistema es controlable..
n = rank(ctrb(A,B));
%Como tiene rnago 3 el sistema es controlable por realimentacion de
%estados.
%ponemos los polos donde nos de la gana: eje [-3 ,-3, -1].
K = acker(A,B,[-3, -3, -1]);
%Construimos la matriz del sistema con realimentacion de estados,
Ar = A-B*K;
%
motor_auto = ss(Ar,[0;0;0],C,D);

%podemos simular la estabilidad en lazo cerrado del sistema autonomo
t = 0:0.01:10;
e =zeros(length(t),1);
[Y,T,X] = lsim(motor_auto,e,t,[3;1;0]); %EL punto de inicio es arbitrario
plot(T,X)
title('sistema autonomo')
%tambien podemos simular que pasa si tenemos una alimentacion FF arbitraria
%con F = 1

motor_unitario = ss(Ar,B,C,D);
e =ones(length(t),1);
figure
[Y,T,X] = lsim(motor_unitario,e,t,[3;1;0]);
plot(T,X)
title('FF unitario (respuesta a escalon)')

%Le calculamos una alimentacion feedforward para llevarlo a su sitio.

F = -inv(C*inv(A-B*K)*B);
%Simulamos con la alimentacion feedforward
t = 0:0.01:15;
e = ones(length(t),1);
motor_FF = ss(Ar,B*F,C,D);
figure
[Y,T,X] = lsim(motor_FF,e,t,[3;1;0]);
plot(T,X)
title('con alimentacion Feed Forward')

%Añadimos finalmente acción integral.
%para ello necesitamos construir el sistema ampliado
n = size(A,1); %sacamos el tamaño del sistema para calcular dimensiones  
Aa = [A zeros(n,1);C,0]; %obteneemos la mtriz ampliada para colocar los polos
Ba = [B;0];
%Comprobamos que el sistema es controlable,
n= rank(ctrb(Aa,Ba));
%colocamos los polos donde queramos: los de lam planta donde estaban y el
%integrador en -2,
K = acker(Aa,Ba,[-3 -3 -1 -2]); %place no deja porque hay polos repetidos
Ai = [A-B*K(1:end-1) -B*K(end); C 0];
Bi = [B*F;-1]; %podemos usar la F de antes
Bi2 = [0;0;0; -1]; %o leminar completamente el feedforward
motor_Fi = ss(Ai,Bi,[C,0],D);
e = ones(length(t),1);
motor_i = ss(Ai,Bi2,[C,0],D);
figure
[Y,T,X] = lsim(motor_Fi,e,t,[2;1;0;0]);
plot(T,X(:,1:3)) %No represento la evolución del integrador
hold on
[Y,T,X] = lsim(motor_i,e,t,[2;1;0;0]);
plot(T,X(:,1:3))
title('Integral y FF/integral solo')

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Recalculamos con estimador...

%en primer lugar comprobamos que es observable...
n = rank(obsv(A,C));
%Asignamos unos polos rapidillos al observador en -11 -10 -9
L = acker(A',C',[-10 -10 -9])';
%comparamos el sistema completo como sistema autonomo 
APE = [A zeros(n); L*C A-L*C];
BPE = zeros(2*n,1);
CPE = [C C]; %añadimos a las salidas tambien la salida estimada...
t = 0:0.01:15;
e = zeros(length(t),1);
motor_E = ss(APE,BPE,CPE,0);
figure
[Y,T,X] = lsim(motor_E,e,t,[3;1;0;0;0;1]);
plot(T,X)
title('Autonomo con estimador')
%Si metemos una entrada escalon el motorcillo rueda feliz..
e = ones(length(t),1);
BPE = [B;B];
motor_E = ss(APE,BPE,CPE,0);
figure
[Y,T,X] = lsim(motor_E,e,t,[3;1;0;0;0;1]);
plot(T,X)
title('respuesta escalon planta y estimador')

%Añadimos realimentación de estados estimados.... Para parar el motorcillo

%No hace falta comprobar la controlabilidad, es igual que la de la planta
%con realimentacion de estados. Colocamos directamente los polos donde
%estaban.
K = acker(A,B,[-3,-3,-1]); %place no deja porque hay polos repetidos
L = acker(A',C',[-10,-10,-9])';
%Montamos ahora las matrices del sistema completo
AER = [A -B*K; L*C A-B*K-L*C];
BER = [B;B];
CER = [C, zeros(1,n)];
motor_ER = ss(AER,BER,CER,0);
figure
t = 0:0.01:10;
e = ones(length(t),1);
[Y,T,X] = lsim(motor_ER,e,t,[3;1;0;1;1;1]); %Los offset no coincidiran??
plot(T,X)
title('respuesta escalon planta realimentacion estimados, F=1')

%añadimos alimentación fedd forward pero ahora bien calculada...
F = -inv(C*inv(A-B*K)*B);
BERF = [B*F;B*F]; %El resto de las matrices no cambia...
motor_ERF= ss(AER,BERF,CER,0);
figure
t = 0:0.01:10;
e = ones(length(t),1);
[Y,T,X] = lsim(motor_ERF,e,t,[3;1;0;1;1;1]); %Los offset no coincidiran??
plot(T,X)
title('respuesta escalon planta realimentacion estimados y FF')

%para fin de fiesta, añadimos un poco de control integral.
%Tenemos que recalcular los valores de K para incluir la k' de la acción
%integral, En realidad, nos valdría el calculo realizado arriba para el
%integrador si no cambiamos de sitio los polos.. pero lo repito


%Añadimos finalmente acción integral.
%para ello necesitamos construir el sistema ampliado
n = size(A,1); %sacamos el tamaño del sistema para calcular dimensiones  
Aa = [A zeros(n,1);C,0]; %obteneemos la mtriz ampliada para colocar los polos
Ba = [B;0];
%Comprobamos que el sistema es controlable,
n= rank(ctrb(Aa,Ba));
%colocamos los polos donde queramos: los de lam planta donde estaban y el
%integrador en -2,
K = acker(Aa,Ba,[-3 -3 -1 -2]); %place no deja porque hay polos repetidos

%Ahora solos nos resta realizar el supermontaje de la señorita pepis...

AEI = [A -B*K(end) -B*K(1:end-1)
    C 0 zeros(1,3)
    L*C -B*K(end) A-B*K(1:end-1)-L*C];
BEI = [B*F; -1; B*F];
CEI = [C 0 zeros(1,3)];

motor_ERI= ss(AEI,BEI,CEI,0);
figure
t = 0:0.01:10;
e = ones(length(t),1);
[Y,T,X] = lsim(motor_ERI,e,t,[3;1;0;0;1;1;1]); %Los offset no coincidiran??
plot(T,X(:,[1:3 5:7])) %no represento la evolucion de integrador
title('respuesta escalon planta realimentacion estimados,integral y FF')

%Podemos eliminar el F en este caso la dif resulta muy pequeña, se podria
%probar con una F más grande y ver qué pasa.
BEI = [zeros(3,1); -1; zeros(3,1)];
motor_ERI= ss(AEI,BEI,CEI,0);
figure
t = 0:0.01:10;
e = ones(length(t),1);
[Y,T,X] = lsim(motor_ERI,e,t,[3;1;0;0;1;1;1]); %Los offset no coincidiran??
plot(T,X(:,[1:3 5:7]))
title('respuesta escalon planta realimentacion estimados,integral sin FF')


%Diseño optimo recalculamos los valores de los polos empleando el
%penalizamos el valor de la intensidad y el voltaje,

Q = [1 0 0; 0 1 0; 0 0 10];
R = 1;
[KQR,S,s] = lqr(A,B,Q,R);
%Como los autovalores son muy pequeños podemos dejar en paz los de L,
%tenemos que recalcular los valores de K para tener ecuneta la acción
%integral,
K = acker(Aa,Ba,[s' -2]);
AEI = [A -B*K(end) -B*K(1:end-1)
    C 0 zeros(1,3)
    L*C -B*K(end) A-B*K(1:end-1)-L*C];
BEI = [zeros(3,1); -1; zeros(3,1)];
CEI = [C 0 zeros(1,3)];
motor_QR= ss(AEI,BEI,CEI,0);
figure
t = 0:0.01:10;
e = ones(length(t),1);
[Y,T,X] = lsim(motor_QR,e,t,[3;1;0;0;1;1;1]); %Los offset no coincidiran??
%plot(T,X(:,[1:3 5:7]))
plot(T,X(:,1:3))
title('respuesta escalon planta realimentacion estimados,QR, integral sin FF')
%volvemos a montar nuestro sistema, Sin feed forward.




