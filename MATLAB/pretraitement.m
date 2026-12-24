%% PHASE 4 - PRETRAITEMENT DU SIGNAL LIDAR BRUT (0000304.NPY)
clc;
clear;
close all;

%% 1. Charger les donnees importees
matFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304.mat';
if ~exist(matFile, 'file')
    error('Fichier %s introuvable. Executez d''abord 02_importation_scan.m.', matFile);
end
load(matFile, 'scan', 'labels');

r_raw = double(scan(:));
N = numel(r_raw);
anglesDeg = linspace(-135, 135, N)';
anglesRad = deg2rad(anglesDeg);

%% 2. Identification des mesures invalides et construction du masque de validite
rMinValid = 0.02;   % distance minimale physique plausible (m)
rMaxValid = 60.0;   % borne haute de portee (m)

isNaNVal   = isnan(r_raw);
isInfVal   = isinf(r_raw);
isNonPos   = r_raw <= rMinValid;
isOutRange = r_raw >= rMaxValid;

invalidMask = isNaNVal | isInfVal | isNonPos | isOutRange;
validMask   = ~invalidMask;

%% 3. Signal pretraite (conservation des mesures valides, marquage NaN des invalides)
r_pre = r_raw;
r_pre(invalidMask) = NaN;

fprintf('=== PRETRAITEMENT DU SIGNAL (0000304.npy) ===\n');
fprintf('Rayons totaux          : %d\n', N);
fprintf('Rayons valides         : %d (%.2f%%)\n', sum(validMask), 100*sum(validMask)/N);
fprintf('Rayons invalides       : %d (%.2f%%)\n', sum(invalidMask), 100*sum(invalidMask)/N);
fprintf('  - NaN / Inf          : %d / %d\n', sum(isNaNVal), sum(isInfVal));
fprintf('  - <= %.2f m          : %d\n', rMinValid, sum(isNonPos));
fprintf('  - >= %.1f m          : %d\n', rMaxValid, sum(isOutRange));

%% 4. Comparaison visuelle Avant / Apres pretraitement
x_raw = r_raw .* cos(anglesRad);
y_raw = r_raw .* sin(anglesRad);

x_pre = r_pre .* cos(anglesRad);
y_pre = r_pre .* sin(anglesRad);

figure('Name', 'Phase 4 - Pretraitement du signal LiDAR', 'Color', 'w');

subplot(1, 2, 1);
plot(anglesDeg, r_raw, '.', 'MarkerSize', 5, 'Color', [0.65 0.65 0.65]);
hold on;
plot(anglesDeg(validMask), r_pre(validMask), '.', 'MarkerSize', 6);
if any(invalidMask)
    plot(anglesDeg(invalidMask), r_raw(invalidMask), 'ro', 'MarkerSize', 7, 'LineWidth', 1.2);
end
grid on;
xlabel('Angle \theta (degres)');
ylabel('Distance r (m)');
title('Distance : brut vs valide');
if any(invalidMask)
    legend('Brut', 'Valide', 'Invalide', 'Location', 'best');
else
    legend('Brut', 'Valide', 'Location', 'best');
end

subplot(1, 2, 2);
plot(x_raw, y_raw, '.', 'MarkerSize', 5, 'Color', [0.7 0.7 0.7]);
hold on;
plot(x_pre, y_pre, '.', 'MarkerSize', 7);
plot(0, 0, 'r+', 'MarkerSize', 10, 'LineWidth', 1.5);
grid on;
axis equal;
xlabel('X (m)');
ylabel('Y (m)');
title('Nuage 2D (X, Y) apres pretraitement');
legend('Brut', 'Valide', 'Capteur (0,0)', 'Location', 'best');

%% 5. Sauvegarde du signal pretraite pour la phase DSP
save('D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_pre.mat', ...
    'r_raw', 'r_pre', 'validMask', 'invalidMask', 'anglesDeg', 'anglesRad', 'labels');