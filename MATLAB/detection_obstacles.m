%% PHASE 7 - DETECTION ET CARACTERISATION DES OBSTACLES (0000304.NPY)
clc;
clear;
close all;

%% 1. Charger les resultats de segmentation de la Phase 6
segFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_seg.mat';
if ~exist(segFile, 'file')
    error('Fichier %s introuvable. Executez d''abord segmentation.m.', segFile);
end
load(segFile, 'resSeg', 'labels');

%% 2. Criteres de detection d'un obstacle autour du robot
distMaxDetection = 10.0;  % Portee maximale de surveillance des obstacles (m)
tailleMinObj     = 0.08;  % Dimension minimale plausible d'un objet (m)
tailleMaxObj     = 6.00;  % Au-dela, il s'agit plutot d'un grand mur continu (m)

%% 3. Caracterisation des groupes pour chaque methode de filtrage
fprintf('=== DETECTION D''OBSTACLES (Portee <= %.1f m, Taille [%.2f ; %.2f] m) ===\n', ...
    distMaxDetection, tailleMinObj, tailleMaxObj);

figure('Name', 'Phase 7 - Detection et boites englobantes des obstacles', 'Color', 'w');

for k = 1:numel(resSeg)
    X = resSeg(k).X;
    Y = resSeg(k).Y;
    cIds = resSeg(k).clusterIds;
    nbClusters = resSeg(k).nbValides;

    obstacles = [];
    obsCount = 0;

    for c = 1:nbClusters
        idx = (cIds == c);
        Xc = X(idx);
        Yc = Y(idx);

        nbPts = numel(Xc);
        xMin = min(Xc); xMax = max(Xc);
        yMin = min(Yc); yMax = max(Yc);
        largeurX = xMax - xMin;
        hauteurY = yMax - yMin;
        envergure = hypot(largeurX, hauteurY);

        xc = mean(Xc);
        yc = mean(Yc);
        dMin = min(hypot(Xc, Yc));

        % Regle de decision : obstacle pertinent autour du robot
        estObstacle = (dMin <= distMaxDetection) && ...
                      (envergure >= tailleMinObj) && ...
                      (envergure <= tailleMaxObj);

        if estObstacle
            obsCount = obsCount + 1;
            obstacles(obsCount).id = obsCount;
            obstacles(obsCount).nbPts = nbPts;
            obstacles(obsCount).xc = xc;
            obstacles(obsCount).yc = yc;
            obstacles(obsCount).dMin = dMin;
            obstacles(obsCount).bbox = [xMin, yMin, max(largeurX, 0.05), max(hauteurY, 0.05)];
            obstacles(obsCount).envergure = envergure;
        end
    end

    resSeg(k).obstacles = obstacles;
    fprintf('%-30s : %2d obstacles detectes (sur %2d clusters)\n', ...
        resSeg(k).nom, obsCount, nbClusters);

    % Affichage graphique avec rectangles englobants et centres
    subplot(2, 2, k);
    plot(X, Y, '.', 'MarkerSize', 5, 'Color', [0.7 0.7 0.7]); hold on;
    plot(0, 0, 'r+', 'MarkerSize', 10, 'LineWidth', 1.5);

    for o = 1:obsCount
        bb = obstacles(o).bbox;
        rectangle('Position', bb, 'EdgeColor', [0.85 0.2 0.1], 'LineWidth', 1.2);
        plot(obstacles(o).xc, obstacles(o).yc, 'bo', 'MarkerSize', 4, 'MarkerFaceColor', 'b');
    end

    grid on;
    axis equal;
    xlabel('X (m)');
    ylabel('Y (m)');
    title(sprintf('%s : %d obstacles', resSeg(k).nom, obsCount));
end

%% 4. Afficher le detail des obstacles detectes pour le Filtre Median (indice 3)
fprintf('\n--- Detail des obstacles detectes (Filtre median M=5) ---\n');
fprintf('%-4s | %-6s | %-15s | %-10s | %-10s\n', 'ID', 'Points', 'Centre (X, Y)', 'Dist min', 'Envergure');
fprintf('-------------------------------------------------------------\n');
obsMed = resSeg(3).obstacles;
for o = 1:numel(obsMed)
    fprintf('#%-3d | %6d | (%5.2f, %5.2f) | %8.2f m | %8.2f m\n', ...
        obsMed(o).id, obsMed(o).nbPts, obsMed(o).xc, obsMed(o).yc, ...
        obsMed(o).dMin, obsMed(o).envergure);
end

%% 5. Sauvegarde pour la Phase 8 (Evaluation avec semantic_label)
save('D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_det.mat', 'resSeg', 'labels', ...
    'distMaxDetection', 'tailleMinObj', 'tailleMaxObj');