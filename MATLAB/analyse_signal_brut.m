%% PHASE 3 - ANALYSE DU SIGNAL LIDAR BRUT (0000304.NPY)
clc;
clear;
close all;

%% 1. Charger les donnees importees a l'etape 2
matFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304.mat';
if ~exist(matFile, 'file')
    error('Fichier %s introuvable. Executez d''abord 02_importation_scan.m.', matFile);
end
load(matFile, 'scan', 'labels');

r = scan(:);
N = numel(r);

%% 2. Echantillonnage angulaire du LiDAR 2D (270 deg, -135 deg a +135 deg)
thetaMinDeg = -135;
thetaMaxDeg = +135;
anglesDeg = linspace(thetaMinDeg, thetaMaxDeg, N)';
anglesRad = deg2rad(anglesDeg);
deltaThetaDeg = mean(diff(anglesDeg));

%% 3. Statistiques descriptives et variations entre rayons voisins
diffR = diff(r);          % r(n+1) - r(n)
absDiffR = abs(diffR);    % amplitude des sauts entre rayons consecutifs

fprintf('=== ANALYSE DU SIGNAL BRUT (0000304.npy) ===\n');
fprintf('Nombre de rayons (N) : %d\n', N);
fprintf('Pas angulaire moyen  : %.4f deg (de %.1f deg a %.1f deg)\n', ...
    deltaThetaDeg, thetaMinDeg, thetaMaxDeg);
fprintf('Distance min / max   : %.4f m / %.4f m\n', min(r), max(r));
fprintf('Moyenne / Mediane    : %.4f m / %.4f m\n', mean(r), median(r));
fprintf('Ecart-type (std)     : %.4f m\n', std(r));
fprintf('Saut |r(n+1)-r(n)| max : %.4f m (moyenne : %.4f m)\n', ...
    max(absDiffR), mean(absDiffR));
fprintf('Sauts > 0.50 m       : %d transitions\n', sum(absDiffR > 0.50));
fprintf('Sauts > 1.00 m       : %d transitions\n', sum(absDiffR > 1.00));

%% 4. Conversion polaire vers coordonnees cartesiennes (X, Y)
x = r .* cos(anglesRad);
y = r .* sin(anglesRad);

%% 5. Visualisation : signal discret r[n], discontinuites et nuage XY
figure('Name', 'Phase 3 - Analyse du signal LiDAR brut (0000304.npy)', 'Color', 'w');

subplot(2, 2, 1);
plot(1:N, r, '-', 'LineWidth', 1.0);
grid on;
xlabel('Indice du rayon n');
ylabel('Distance r[n] (m)');
title('Signal discret r[n] en fonction de l''indice');

subplot(2, 2, 2);
plot(anglesDeg, r, '.', 'MarkerSize', 6);
grid on;
xlabel('Angle \theta (degres)');
ylabel('Distance r (m)');
title('Profil de distance selon l''angle (-135\circ a +135\circ)');

subplot(2, 2, 3);
plot(anglesDeg(1:end-1), absDiffR, '-', 'LineWidth', 0.9);
hold on;
yline(0.5, '--r', 'Seuil 0.5 m');
grid on;
xlabel('Angle \theta (degres)');
ylabel('|\Delta r| (m)');
title('Variations / discontinuites entre rayons voisins');

subplot(2, 2, 4);
if exist('labels', 'var') && ~isempty(labels) && numel(labels) == N
    scatter(x, y, 14, labels(:), 'filled');
    colormap(jet);
    cb = colorbar;
    cb.Label.String = 'Classe (evaluation)';
    title('Nuage 2D (X, Y) colore par label (evaluation)');
else
    plot(x, y, '.', 'MarkerSize', 7);
    title('Nuage de points 2D brut (X, Y)');
end
hold on;
plot(0, 0, 'r+', 'MarkerSize', 10, 'LineWidth', 1.5);
grid on;
axis equal;
xlabel('X (m)');
ylabel('Y (m)');