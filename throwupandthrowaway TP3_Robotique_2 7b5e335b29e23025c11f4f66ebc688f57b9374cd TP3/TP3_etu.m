% L3 Elec/Méca – LU3MEE01
% TP3

clear all
clc

% Paramètres de la communications série
PORT = 31;   % A modifier avec le n° du port COM utilisé
offset=512
ID=[1,2,3];
%%
%Q2 Remise a 0
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)
%%
%Q3
THf = mod_geo_dir(modele)
angle=pi/2
R=rotation_Z_etu(angle)

a=inv_rotation_Z_etu(R)
%A Sans les limites

for test = 1:3 %Boucle de positions aléatoires

position=[pi,0,0] + randn(3,1)
modele.setAngularPosition(position)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
waitforbuttonpress 

end
%%
% Remise a 0
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)


%B Avec les limites


position=[pi/3,pi,pi];

pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
for k=1:3   %Mise en place d'une nouvelle position aux valeurs angulaires limites
val_min=val_min_ID(k);
val_max=val_max_ID(k);

pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
new_pos(k)=step2angle(pos_check(k),offset); 
end

modele.setAngularPosition(new_pos)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180

for m=1:3
    pos=pos_check(m);
    maquette.setSpeed(ID(m),100);
    maquette.setStepPosition(ID(m),pos);
end


waitforbuttonpress 
%%
% Remise a 0
%B Avec les limites
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512]; 
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    
modele.plot(0,'blue',0)

position=[-pi/4,pi/2,-pi];
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);

    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
end

modele.setAngularPosition(new_pos)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180

for k=1:3
    pos=pos_check(k);
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end


waitforbuttonpress 
%%
position=[-pi/2,-pi/2,-pi/2];
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);

    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
end

modele.setAngularPosition(new_pos)
modele.plot(0,'red',1)
clc
THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180

for k=1:3
    pos=pos_check(k);
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end


waitforbuttonpress 
%%
%Q4 En ce qui concerne la trajectoire du robot dans l'espace opérationnel,
%nous ne pouvons pas la controler. Mais le robot fait en sorte d'avoir le
%déplacement le plus efficace possible, en prenant en compte les angles
%limites.

%%
%Q5 et Q6 

position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    

target=[-0.5,-0.5,pi/2]
 %Arrivée de l'extrémité du bras vers une position donnée

[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(3))

n=50

while n>1

position=[q1(1)/n,q1(2)/n,q1(3)/n]%angles
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),100);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
n=n-1
end
waitforbuttonpress 
%%
%Essaie avec l'autre configuration

position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    

target=[-0.5,-0.5,pi/2]
 %Arrivée de l'extrémité du bras vers une position donnée

[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(3))

n=50

while n>1

position=[q2(1)/n,q2(2)/n,q2(3)/n]%angles
pos_check=zeros(1,length(position));
new_pos=zeros(1,length(position));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),100);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
n=n-1
end
waitforbuttonpress 
%%
%Essaie avec l'autre configuration et autre discretisation

position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end    

waitforbuttonpress 
target=[-0.5,-0.5,pi/2]
 %Arrivée de l'extrémité du bras vers une position donnée

[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(3))

n=70
deltap= ([q1(1),q1(2),q1(3)]-[0,0,0])/n
while n>1
position_2= position(1:3) + deltap(1:3);%angles
pos_check=zeros(1,length(position_2));
new_pos=zeros(1,length(position_2));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset);
    position(k)=new_pos(k);
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),50);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
position=position_2;
n=n-1
end

%%
%Génération de trajectoires

% définir une position de depart et une position d'arrivée
%  (x,y,theta)
% définir le nombre de points n = 30 par exemple
% discrétisation de la trajectoire  
% calcul des valeurs des articulations q avec mod_geo_inv
% mod_geo_inv va nous donner deux solutions q1 et q2
%      donc faut choisir une seule solution
% utiliser step2angle pour convertir le pas en angle
%%
%Bonus 1 on essaie un quart de cercle
clc
%position initiale
position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end  

T=modele.mod_geo_dir();
xi=[T(1:1),T(1:2),inv_rotation_Z_etu(THf(1:3,1:3))/pi*180]

waitforbuttonpress

target=[0,0,0,-90];
 %Arrivée de l'extrémité du bras vers une position donnée
position=[0,0,0]
[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(4))
n=50
deltap= ([q1(1),q1(2),q1(3)]-[0,0,0])/n
while n>1
position_2= position(1:3) + deltap(1:3);%angles
pos_check=zeros(1,length(position_2));
new_pos=zeros(1,length(position_2));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
    position(k)=new_pos(k);
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),100);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
position=position_2;
n=n-1

end

%%
%Bonus 1 on essaie une ligne
clc
%position initiale
position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end  

T=modele.mod_geo_dir();
xi=[T(1:1),T(1:2),inv_rotation_Z_etu(THf(1:3,1:3))/pi*180]

waitforbuttonpress

target=[2,0,0,0];
 %Arrivée de l'extrémité du bras vers une position donnée
position=[0,0,0]
[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(4))
n=50
deltap= ([q1(1),q1(2),q1(3)]-[0,0,0])/n
while n>1
position_2= position(1:3) + deltap(1:3);%angles
pos_check=zeros(1,length(position_2));
new_pos=zeros(1,length(position_2));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
    position(k)=new_pos(k);
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),100);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
position=position_2;
n=n-1

end
%%
%Bonus 1 on essaie la lettre L
clc
%position initiale
position=[0,0,0]%angles

modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end  

waitforbuttonpress

T=modele.mod_geo_dir();
%xi=[T(1:1),T(1:2),inv_rotation_Z_etu(THf(1:3,1:3))/pi*180]
n=50
%Coord des points pour faire la lettre
THETA=zeros(n)

X0=2.76
Y0=0



X1=2
Y1=0

R_x1=linspace(X0,X1,n)
R_y1=linspace(Y0,Y1,n)

X2=2
Y2=0.4

R_x2=linspace(X1,X2,n)
R_y2=linspace(Y1,Y2,n)



target=[R_x1,R_y1,0,THETA];

position=[0,0,0]
[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(4))

deltap= ([q1(1),q1(2),q1(3)]-[0,0,0])/n
while n>1
position_2= position(1:3) + deltap(1:3);%angles
pos_check=zeros(1,length(position_2));
new_pos=zeros(1,length(position_2));
val_min_ID=[190,144,144];%en step
val_max_ID=[834,880,880];%en step
    for k=1:3
    val_min=val_min_ID(k);
    val_max=val_max_ID(k);   
    pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
    new_pos(k)=step2angle(pos_check(k),offset); 
    position(k)=new_pos(k);
    end
    for k=1:3
        pos=pos_check(k);
        maquette.setSpeed(ID(k),100);
        maquette.setStepPosition(ID(k),pos);
    end
    
modele.setAngularPosition(position)
modele.plot(0,'blue',1)

THf = mod_geo_dir(modele)

ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
drawnow %Tracé du déplacement de l'extrémité
position=position_2;
n=n-1

end
%%
%Bonus 1 on essaie une lettre
clc
%position initiale
position=[0,0,0]%angles


modele.setAngularPosition(position)
modele.plot(0,'red',0)
modele=robot('model', [0.93,0.93,0.9])
maquette = robot('real',PORT,1000000)
for k=1:3
    pos=[512];
    maquette.setSpeed(ID(k),100);
    maquette.setStepPosition(ID(k),pos);
end  

T=modele.mod_geo_dir();
xi=[T(1:1),T(1:2),inv_rotation_Z_etu(THf(1:3,1:3))/pi*180]
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
waitforbuttonpress
%on veut faire un L
target1=[2,0,0,0];
target2=[2,0,0,0];
lettre={target1,target2};
 %Arrivée de l'extrémité du bras vers une position donnée
position=[0,0,0];
y1=(target1-position)/norm(target1-position)
y2=(target2-target1)/norm(target2-target1)
[q1,q2]=modele.mod_geo_inv(target(1),target(2),target(4));
n=50;
deltap= ([q1(1),q1(2),q1(3)]-[0,0,0])/n
for i=1:3
while modele.getStepPosition(Id(i))~=target1(i)
    
end
end
while n>1
    position_2= position(1:3) + deltap(1:3);%angles
    pos_check=zeros(1,length(position_2));
    new_pos=zeros(1,length(position_2));
    val_min_ID=[190,144,144];%en step
    val_max_ID=[834,880,880];%en step
    for k=1:3
        val_min=val_min_ID(k);
        val_max=val_max_ID(k);   
        pos_check(k) = limit(angle2step(position(k),offset),val_min,val_max);
        new_pos(k)=step2angle(pos_check(k),offset); 
        position(k)=new_pos(k);
    end
    for k=1:3
            pos=pos_check(k);
            maquette.setSpeed(ID(k),100);
            maquette.setStepPosition(ID(k),pos);
    end

    modele.setAngularPosition(position)
    modele.plot(0,'blue',1)

    THf = mod_geo_dir(modele)

    ang_ee = inv_rotation_Z_etu(THf(1:3,1:3))/pi*180
    drawnow %Tracé du déplacement de l'extrémité
    position=position_2;
    n=n-1

end