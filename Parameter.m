%------Tempomat mit ACC------%
% Parameter-Skript: definiert alle Variablen, die Modell.slx im
% Base Workspace erwartet (v, lambda, cw, m, L, R, A, i, r, K1, K2, n,
% ir, alpha, g, taud, dsoll).

% Plots (pzmap/Bode) ein- oder ausschalten.
% false = schnell, keine Figures beim Simulationsstart
plots = false;

ts = -1;
s = tf('s');
z = tf('z', ts);

% Sollgeschwindigkeit
v = 33.33;

%------------------------<Fahrzeugdaten>--------------------%

% Drehmassenzuschlagsfaktor
lambda = 1.3;
% Cw-Wert
cw = 0.3;
% Masse
m = 1700;
% Induktivitaet des Motors
L = 0.001;
% Widerstandswert des Motors
R = 0.0556;
% Stirnflaeche des Fahrzeuges
A = 2.2;
% Uebersetzung des kompletten Antriebsstranges
i = 9;
% Reifenradius
r = 0.3;
% Maschinenkonstante K1
K1 = 0.5;
% Maschinenkonstante K2
K2 = 0.4;
% Wirkungsgrad
n = 0.8;

%----------<Umgebungsspezifische Eigenschaften>------------%

% Rollreibungskoeffizient zwischen Reifen und Fahrbahn
ir = 0.015;
% Steigungswert in Grad
alpha = 6;
% Erdbeschleunigung
g = 9.81;

%----------------------<Zielfahrzeug>----------------------%

taud = 5;
dsoll = 50;

%-----------------------<Funktionen>-----------------------%

% Uebertragungsfunktion
G = (K2*n*i/((L*m*r)*s^2 + ((R*r*m))*s + (K1*K2*i*i)/r));
Gz = c2d(G, 0.1);

% Formel fuer den offenen Regelkreis hier fuer K=1
K = 1;
G0 = K*K2*i*n/(s*(s+53.6));
G0z = c2d(G0, 0.1);

%--------------------<Diagramme (optional)>-----------------%
if plots
    figure(1); pzmap(G);
    figure(2); pzmap(Gz);
    figure(3); bode(G0);
    figure(4); bode(G0z);
end
