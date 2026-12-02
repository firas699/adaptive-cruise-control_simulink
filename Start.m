% Start.m - Startskript fuer Modell.slx (Tempomat mit ACC)
% Ausfuehren: Start im Command Window eingeben oder auf "Run" klicken.

% 1) In den Ordner wechseln, in dem dieses Skript liegt
%    (loest "Unrecognized function or variable 'Parameter'")
cd(fileparts(mfilename('fullpath')));

% 2) Workspace aufraeumen: alte Variablen (z.B. i = 81, m als struct)
%    koennten sonst mit den Modellparametern kollidieren
close all;
clear;
clc;

% 3) Parameter laden (plots = false in Parameter.m -> keine Figures)
Parameter;

% 4) Modell oeffnen und simulieren (120 s, ode45)
open_system('Modell');
sim('Modell');

disp('Simulation fertig. Scope1 doppelklicken, um die Ergebnisse zu sehen.');
