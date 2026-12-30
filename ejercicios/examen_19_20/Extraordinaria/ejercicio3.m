close all
clear all
%Forma canomica de observador, (no es la �nica posible)
A=[-9 1 0; -23 0 1; -15 0 0]
B = [1;2;2]
C =[1 0 0]
D = 0


%obtener un una representacion en variable de estados diagonal del sistema 
%y la matrix de de transicion de estados en dicha representaci�n,
 [M L] = eig(A)
 %se podr�a hacer a mano...
 %recordar que A = M*L*M^-1
 % BL = M^-1*B
 % CL = C*M
 % el sistema diagonal queda:
 % dotz = AL*z +BL*u
 % y = CL * z
 syms t
 mL = expm(L*t)
 %obtener  la salida del sistema para tres entradas que cada un excite 
 %un solo modo dels indicar enrtasa y salida
 %corresponder�an a los autovectores 
 x0 = eye(3)
 % la primero es trasformar la entrada
 %y la respuesta del sistema sera
 y0 = C * M * mL*x0
 %Simplificar los numeros no pasa nada
 
 %Emplear el sistema diagonal para encontrar la respuesta a una entrada
 %escalon de magnitud 15 y condiciones iniciales nulas
 z = L^-1*(mL-eye(3))*M^-1*B * 15
 zs = vpa(z,5) %simplifica las expresiones considerando solo 4 decimales
 x = M * z
 y=  C * x
 ys = vpa(y,4)
%Para determinar la funcion de transferencia simbolica
syms x1 x2 x3 s t
Gs = simplify(C*(s*eye(3) - A)^-1*B + D)

%podemos comprobar que coincide con la que daria matlab,
sys = ss(A,B,C,D)
G = tf(sys)
%Para comprobar la soluci�n estacionaria
step(15*G)