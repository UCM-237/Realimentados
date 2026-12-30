function pintabloque(x,L)
%para los incredulos... que todavía subestiman el poder de la Fuerza...

%la figura esta ajustada para la ventana de mi ordenata asi que a lo mejor
%en el tuyo se ve un poco raro. Si es así, comenta la linea siguiente
%la velocidad a la que se muestra el gráfico no corresponde con la
%velocidad real del sistema (evidentemente)
figure('position',[100,100,1750,350])
%title('Caveat: la velocidad a la que se mueve no corresponde con la velocidad real')
for i = 1:size(x,1)
    axis([min(x(:,2))-0.5, max(x(:,2))+0.5, -0.2, 0.7])%-min(x(:,2))+max(x(:,2))-0.2])
    hold on
     if x(i,1)>pi/2
         cs = cos(0);
         ss = 0;
     elseif x(i,1)<-pi/2
         cs = cos(pi);
         ss = 0;
     else
        cs = cos(pi/2-x(i,1));
        ss = sin(pi/2-x(i,1)); 
     end
    h1 =patch([x(i,2)-0.2 x(i,2)+0.2 x(i,2)+0.2 x(i,2)-0.2],[-0.2 -0.2 0 0],'r');
    h2 =plot([x(i,2),x(i,2)+L*cs],[0,L*ss],'k','Linewidth',2);
    h3 =plot(x(i,2)+L*cs,L*ss,'o','MarkerSize',25,'MarkerFaceColor','b');
    drawnow
     if i == size(x,1)
         %esto es una pequeña chapuza para que no borre la posición
         %final...
         break
     end
     
    delete(h1)
    delete(h2)
    delete(h3)
    
end