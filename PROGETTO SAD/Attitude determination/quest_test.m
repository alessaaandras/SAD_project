%% SAD-53 - QUEST Testbench

clc
clear
close all

%% Reference vectors - Inertial frame
%inventiamo due vettori inerziali non paralleli

s_N = [1; 0; 0]; %hp sole si trova su xb

B_N = [1; 2; 3]; %bn con direzione arbitratia che a pvviamente normalizzata
B_N = B_N/norm(B_N);

%% True attitude
%imponiamo un assetto noto (in modo da conoscere la soluzione corretta del
%problema), non la fornisco al quest, mi serve solo per verificare quanto
%il quest funzioni bene
A_true = [0 0 -1;
    0 1  0;
    1 0  0];

%% Ideal measured vectors - Body frame
% simuliamo le misure dei sensori: queste sono le misure che ci fornirebbero 
% due sensori ideali se il satellite avesse proprio quell'assetto.
s_B_meas = A_true*s_N;
B_B_meas = A_true*B_N;

%% Measurement weights
% da scegliere in base all'accuratezza dei sensori, quest sono di prova
w_s = 0.9;
w_m = 0.1;