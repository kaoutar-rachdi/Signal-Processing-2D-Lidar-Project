%% PHASE 5 - FILTRAGE NUMERIQUE DSP (0000304.NPY)
clc;
clear;
close all;

%% 1. Charger le signal pretraite de la Phase 4
preFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_pre.mat';
if ~exist(preFile, 'file')
    error('Fichier %s introuvable. Executez d''abord 04_pretraitement.m.', preFile);
end
load(preFile, 'r_raw', 'r_pre', 'validMask', 'anglesDeg', 'anglesRad', 'labels');

x = r_pre(:);
N = numel(x);

% Pour le filtre FIR (qui necessite un signal fini), on interpole les eventuels NaN
if any(isnan(x))
    x_for_fir = fillmissing(x, 'linear', 'EndValues', 'nearest');
else
    x_for_fir = x;
end

%% 2. Parametres des trois filtres (test initial : fenetre 5 / FIR ordre 16, Wn = 0.15)
winLen = 5; % taille de fenetre impaire pour moyenne glissante et median

% 2a. Moyenne glissante centree (fenetre winLen)
h_ma = ones(winLen, 1) / winLen;
y_ma = filter(h_ma, 1, [x_for_fir; repmat(x_for_fir(end), floor(winLen/2), 1)]);
y_ma = y_ma((floor(winLen/2)+1):(floor(winLen/2)+N));

% 2b. Filtre median (fenetre winLen)
if exist('medfilt1', 'file')
    y_med = medfilt1(x_for_fir, winLen, 'truncate');
else
    y_med = movmedian(x_for_fir, winLen);
end

% 2c. Filtre FIR passe-bas (ordre 16, Wn = 0.15, phase zero via filtfilt)
ordreFIR = 16;
Wn = 0.15; % frequence normalisee (0 < Wn < 1, 1 = demi-frequence d'echantillonnage)
b_fir = fir1(ordreFIR, Wn);
y_fir = filtfilt(b_fir, 1, x_for_fir);

%% 3. Indicateurs simples de lissage et de variation
var_raw = var(diff(x_for_fir));
var_ma  = var(diff(y_ma));
var_med = var(diff(y_med));
var_fir = var(diff(y_fir));

maxDiff_raw = max(abs(diff(x_for_fir)));
maxDiff_ma  = max(abs(diff(y_ma)));
maxDiff_med = max(abs(diff(y_med)));
maxDiff_fir = max(abs(diff(y_fir)));

fprintf('=== COMPARAISON DES FILTRES (0000304.npy) ===\n');
fprintf('%-22s | %-14s | %-14s\n', 'Signal', 'Var(diff(r))', 'Max |r(n+1)-r(n)|');
fprintf('------------------------------------------------------------\n');
fprintf('%-22s | %14.6f | %14.4f m\n', 'Brut / Pretraite', var_raw, maxDiff_raw);
fprintf('%-22s | %14.6f | %14.4f m\n', sprintf('Moyenne glissante (%d)', winLen), var_ma, maxDiff_ma);
fprintf('%-22s | %14.6f | %14.4f m\n', sprintf('Filtre median (%d)', winLen), var_med, maxDiff_med);
fprintf('%-22s | %14.6f | %14.4f m\n', sprintf('FIR passe-bas (N=%d)', ordreFIR), var_fir, maxDiff_fir);

%% 4. Visualisation comparative des profils et d'un zoom sur les discontinuites
figure('Name', 'Phase 5 - Comparaison des filtres DSP (0000304.npy)', 'Color', 'w');

subplot(2, 2, 1);
plot(anglesDeg, x_for_fir, '.', 'MarkerSize', 4, 'Color', [0.65 0.65 0.65]); hold on;
plot(anglesDeg, y_ma, '-', 'LineWidth', 1.1);
grid on;
xlabel('Angle \theta (degres)'); ylabel('Distance r (m)');
title(sprintf('Moyenne glissante (M=%d)', winLen));
legend('Brut', 'Moy. glissante', 'Location', 'best');

subplot(2, 2, 2);
plot(anglesDeg, x_for_fir, '.', 'MarkerSize', 4, 'Color', [0.65 0.65 0.65]); hold on;
plot(anglesDeg, y_med, '-', 'LineWidth', 1.1);
grid on;
xlabel('Angle \theta (degres)'); ylabel('Distance r (m)');
title(sprintf('Filtre median (M=%d)', winLen));
legend('Brut', 'Median', 'Location', 'best');

subplot(2, 2, 3);
plot(anglesDeg, x_for_fir, '.', 'MarkerSize', 4, 'Color', [0.65 0.65 0.65]); hold on;
plot(anglesDeg, y_fir, '-', 'LineWidth', 1.1);
grid on;
xlabel('Angle \theta (degres)'); ylabel('Distance r (m)');
title(sprintf('FIR passe-bas (ordre %d, Wn=%.2f)', ordreFIR, Wn));
legend('Brut', 'FIR', 'Location', 'best');

subplot(2, 2, 4);
% Zoom sur la zone de forte variation (-40 deg a +100 deg)
idxZoom = (anglesDeg >= -40) & (anglesDeg <= 100);
plot(anglesDeg(idxZoom), x_for_fir(idxZoom), '.', 'MarkerSize', 5, 'Color', [0.65 0.65 0.65]); hold on;
plot(anglesDeg(idxZoom), y_ma(idxZoom), '-', 'LineWidth', 1.0);
plot(anglesDeg(idxZoom), y_med(idxZoom), '-', 'LineWidth', 1.0);
plot(anglesDeg(idxZoom), y_fir(idxZoom), '-', 'LineWidth', 1.0);
grid on;
xlabel('Angle \theta (degres)'); ylabel('Distance r (m)');
title('Zoom (-40\circ a +100\circ) : contours et transitions');
legend('Brut', 'Moy. glissante', 'Median', 'FIR', 'Location', 'best');

%% 5. Sauvegarde des signaux filtres pour les phases suivantes
save('D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_filtres.mat', ...
    'x_for_fir', 'y_ma', 'y_med', 'y_fir', 'anglesDeg', 'anglesRad', 'labels');