function p = angle2step(q,offset)
% ANGLE2STEP convertit la valeur angulaire Q (rad) en une valeur de pas
% moteur P.
% OFFSET permet de spécifier à quelle valeur de pas moteur correspond la
% valeur angulaire 0.
q = mod(q + pi, 2*pi) - pi;
    
p=(q*1024*180)/(300*pi)+offset; 
 %p = offset+(q*offset)/150;
end

 

