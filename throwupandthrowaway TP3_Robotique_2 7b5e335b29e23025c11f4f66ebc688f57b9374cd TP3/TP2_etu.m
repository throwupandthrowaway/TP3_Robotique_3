% L3 Elec/Méca – LU3MEE01
% TP2

clear all
clc

% Paramètres de la communications série
PORT = 21;      % A modifier avec le n° du port COM utilisé
maquette = robot('real',PORT,1000000);% Connexion aux moteurs
%% 2.1 Prise en main du contrôle des moteurs
% =========================================================================
ID = 3;                                 % ID du moteur terminal
  


% 2.1.6 : utilisation de la fonction setStepPosition
maquette.setSpeed(ID,100);
pos=[300];
maquette.setStepPosition(ID,pos);

% 2.1.7 : utilisation de la fonct ion setSpeed
ID = 2;
maquette.setSpeed(ID,100);
pos=[600];
maquette.setStepPosition(ID,pos);

waitforbuttonpress;   

ID = 2;
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,pos);
ID = 3 ;
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,pos);
%% 2.2 Caractérisation des actionneurs
% =========================================================================

% 2.2.12 : tracé des positions en fonction du temps
%BROUILLON
%ID = 3;

%maquette.setStepPosition(ID,pos);

%offset=512

% position=[pi,0,step2angle(pos,offset)]
% modele=robot('model', [0.5,0.3,0.2]);
% modele.setAngularPosition(position)
% modele.plot(0,'red',0);


ID=3
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,300);

waitforbuttonpress

offset=512
maquette.setSpeed(ID,100);

Pos=[];
Speed=[];
Tps=[];

k=1;
tic;
maquette.setStepPosition(ID,850);

while maquette.isMoving(ID)     
    Tps(k)=toc;
    Pos(k)=maquette.getStepPosition(ID);
    Speed(k)=maquette.getSpeed(ID);
    k=k+1;
    
end
%%
% 2.2.12 : tracé des positions en fonction du temps
ID=3
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,300);

waitforbuttonpress

offset=512
maquette.setSpeed(ID,100);

Pos=[];
Speed=[];
Tps=[];

k=1;
tic;
maquette.setStepPosition(ID,850);

while maquette.isMoving(ID)     
    Tps(k)=toc;
    Pos(k)=maquette.getStepPosition(ID);
    k=k+1;
    
end

%% 
% 2.2.14 : tracé des vitesses en fonction du temps
ID=3
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,300);

waitforbuttonpress

offset=512
maquette.setSpeed(ID,100);

Pos=[];
Speed=[];
Tps=[];

k=1;
tic;
maquette.setStepPosition(ID,850);

while maquette.isMoving(ID)     
    Tps(k)=toc
    Speed(k)=maquette.getSpeed(ID)
    k=k+1;
    pause(0.01)
end


%%
%2.2.15
vel_diff = [0 diff(Pos) ./ diff(Tps)];
%%
%Tracés pour 2.2.12 et 2.2.14 et 2.2.15
figure()
subplot(2,1,1)
plot(Tps,Pos)
title('Position en fonction du temps')
xlabel('t')
ylabel('x(t)')

subplot(2,1,2)
plot(Tps,Speed)
hold on
plot(Tps,vel_diff)
xlabel('t')
ylabel('$\dot{\theta}$','Interpreter','latex')
legend('motor','matlab')
title('vitesse de rotation en  fonction du temps')

maquette.setSpeed(ID,100);
maquette.setStepPosition(ID,512);



%%
%%
% 2.2.16 : répétabilité des vitesses et positions 
% voire 12
% À compléter

% 2.2.19 : tracé des positions en fonction du temps pour le 1er moteur

ID=1;
offset=512;
maquette.setSpeed(ID,50);
maquette.setStepPosition(ID,512);

waitforbuttonpress

tic;
Pos=[];
Speed=[];
Tps=[];
k=1;
maquette.setStepPosition(ID,1000)
while maquette.isMoving(ID)     
    Tps(k)=toc;
    Pos(k)=maquette.getStepPosition(ID);
    Speed(k)=maquette.getSpeed(ID);
    k=k+1;
end

vel_diff = [0 diff(Pos) ./ diff(Tps)];


figure()
subplot(2,1,1)
plot(Tps,Pos)
title('Position en fonction du temps pour M1')
xlabel('t')
ylabel('x(t)')

subplot(2,1,2)
plot(Tps,Speed)
hold on
plot(Tps,vel_diff)
legend('motor','matlab')% À compléter
xlabel('t')
ylabel('$\dot{\theta}$','Interpreter','latex')
legend('motor','matlab')
title('vitesse de rotation en  fonction du temps pour M1')
%% 2.3 Maquette du robot 3R plan
% =========================================================================
% À compléter

%%
%tests pour des vitesses allant de 0 a 2047
ID=2

v_rot=[10,50,100,200,400,800,1600,2000]
figure()
for i=1:length(v_rot)-1
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,250);

waitforbuttonpress

offset=512
maquette.setSpeed(ID,v_rot(i));


Speed=[];
Tps=[];

k=1;
tic;
maquette.setStepPosition(ID,850);

while maquette.isMoving(ID)     
    Tps(k)=toc
    Speed(k)=maquette.getSpeed(ID)*11.1/100
    k=k+1;
    
end

%subplot(length(v_rot),1,i)
plot(Tps,Speed)

hold on
end
maquette.setSpeed(ID,100);
pos=[512];
maquette.setStepPosition(ID,250);

waitforbuttonpress

offset=512
maquette.setSpeed(ID,2000);

Speed=[];
Tps=[];

k=1;
tic;
maquette.setStepPosition(ID,850);

while maquette.isMoving(ID)     
    Tps(k)=toc
    Speed(k)=maquette.getSpeed(ID)*11.1/100
    k=k+1;
    
end
plot(Tps,Speed)
title('vitesses en fonction du temps pour M1')
xlabel('t')
ylabel('vitesse (tour/min)')
xlim([0 6.2])

