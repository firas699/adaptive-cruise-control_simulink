                %------Tempomat mit ACC------%
ts=-1;                
s = tf('s');
z = tf('z',ts);

%Sollgeschwindigkeit
v=33.33;

%------------------------<Fahrzeugdaten>--------------------%

% Drehmassenzuschlafgsfaktor 
lambda=1.3; 
% Cw-Wert 
cw=0.3; 
% Masse
m=1700;
% Induktivität des Motors
L=0.001; 
% Widerstandswert des Motors
R=0.0556; 
% Stirnfläche des Fahrzeuges
A=2.2; 
% Übersetzung des kompletten Antriebsstranges 
i=9; 
% Reifenradius
r=0.3;  
% Maschinenkonstante K1
K1=0.5;
% Maschinenkonstante K2
K2=0.4;
% Wirkungsgrad
n=0.8;               

%----------<Umgebungsspezifische Eigenschaften>------------%

% Rollreibungskoeffizient zwischen Reifen und Fahrbahn
ir=0.015; 
% Steigunswert in Grad
alpha=6;            
% Erdbeschleunigung 
g=9.81;

%----------------------<Zielfahrzeug>----------------------%

taud=5;
dsoll=50;

%-----------------------<Funktionen>-----------------------%

% Übertragungsfunktion 
G=(K2*n*i/((L*m*r)*s^2+((R*r*m))*s+(K1*K2*i*i)/r));
Gz=c2d(G,0.1);

% Pol- und Nullstellen  
figure (1)
pzmap(G);

figure(2)
pzmap(Gz);

% Formel für den offenen Regelkreis hier für K=1
K=1;
G0=K*K2*i*n/(s*(s+53.6));
G0z=c2d(G0,0.1);
%--------------------<Bode-Diagramm>------------------------%
figure(3)
bode(G0);

figure(4)
bode(G0z);




