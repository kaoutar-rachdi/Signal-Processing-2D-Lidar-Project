%% PHASE 6 - CONVERSION GEOMETRIQUE XY ET SEGMENTATION PAR SAUT DE DISTANCE
clc;
clear;
close all;

%% 1. Charger les signaux filtres de la Phase 5
filtFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_filtres.mat';
if ~exist(filtFile, 'file')
    error('Fichier %s introuvable. Executez d''abord le script de filtrage.', filtFile);
end
load(filtFile, 'x_for_fir', 'y_ma', 'y_med', 'y_fir', 'anglesRad', 'labels');

%% 2. Parametres de segmentation geometrique
seuilDist = 0.35;   % Seuil de rupture euclidienne entre deux points voisins (en metres)
minPtsCluster = 3;  % Nombre minimal de points pour conserver un groupe valide

%% 3. Appliquer la segmentation sur les 4 signaux (Brut, Moyenne, Median, FIR)
signaux = {x_for_fir, y_ma, y_med, y_fir};
nomsMethodes = {
    'Sans filtrage (Brut)'
    'Moyenne glissante (M=5)'
    'Filtre median (M=5)'
    'FIR passe-bas (N=16, Wn=0.15)'
};

resSeg = struct();
fprintf('=== COMPARAISON DE LA SEGMENTATION (Seuil = %.2f m, MinPts = %d) ===\n', ...
    seuilDist, minPtsCluster);
fprintf('%-30s | %-12s | %-15s\n', 'Methode', 'Clusters tot', 'Clusters >= 3pts');
fprintf('-------------------------------------------------------------------\n');

figure('Name', 'Phase 6 - Segmentation geometrique 2D (0000304.npy)', 'Color', 'w');

for k = 1:4
    r_cur = signaux{k}(:);
    X = r_cur .* cos(anglesRad);
    Y = r_cur .* sin(anglesRad);

    [clusterIds, nbTotal, nbValides] = segmenterScanXY(X, Y, seuilDist, minPtsCluster);

    resSeg(k).nom = nomsMethodes{k};
    resSeg(k).X = X;
    resSeg(k).Y = Y;
    resSeg(k).clusterIds = clusterIds;
    resSeg(k).nbTotal = nbTotal;
    resSeg(k).nbValides = nbValides;

    fprintf('%-30s | %12d | %15d\n', nomsMethodes{k}, nbTotal, nbValides);

    subplot(2, 2, k);
    idxVal = clusterIds > 0;
    scatter(X(idxVal), Y(idxVal), 14, clusterIds(idxVal), 'filled');
    hold on;
    if any(~idxVal)
        plot(X(~idxVal), Y(~idxVal), 'kx', 'MarkerSize', 4);
    end
    plot(0, 0, 'r+', 'MarkerSize', 10, 'LineWidth', 1.5);
    colormap(lines(max(nbValides, 1)));
    grid on;
    axis equal;
    xlabel('X (m)');
    ylabel('Y (m)');
    title(sprintf('%s (%d groupes)', nomsMethodes{k}, nbValides));
end

%% 4. Sauvegarder les resultats de segmentation pour la Phase 7 (Detection)
save('D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_seg.mat', 'resSeg', 'seuilDist', 'minPtsCluster', 'labels');

%% Fonction locale de segmentation geometrique par distance euclidienne
function [clusterIds, nbTotal, nbValides] = segmenterScanXY(X, Y, seuilDist, minPtsMin)
    N = numel(X);
    rawIds = zeros(N, 1);
    curId = 1;
    rawIds(1) = curId;

    for i = 2:N
        d = hypot(X(i) - X(i-1), Y(i) - Y(i-1));
        if d > seuilDist
            curId = curId + 1;
        end
        rawIds(i) = curId;
    end

    nbTotal = curId;
    clusterIds = zeros(N, 1);
    validCounter = 0;

    for c = 1:nbTotal
        idx = (rawIds == c);
        if sum(idx) >= minPtsMin
            validCounter = validCounter + 1;
            clusterIds(idx) = validCounter;
        end
    end
    nbValides = validCounter;
end