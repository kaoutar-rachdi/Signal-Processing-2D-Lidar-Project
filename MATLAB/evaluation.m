%% PHASE 8 - EVALUATION QUANTITATIVE (PRECISION, RAPPEL, F1, TEMPS)
clc;
clear;
close all;

%% 1. Charger les donnees de detection et le signal pretraite
detFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_det.mat';
preFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_pre.mat';
if ~exist(detFile, 'file') || ~exist(preFile, 'file')
    error('Fichiers .mat manquants. Verifiez les etapes precedentes.');
end
load(detFile, 'resSeg', 'labels', 'distMaxDetection', 'tailleMinObj', 'tailleMaxObj');
load(preFile, 'r_raw', 'anglesRad');

r = r_raw(:);
labels = labels(:);
N = numel(r);

%% 2. Inspecter la repartition des classes dans semantic_label (0000304.npy)
classesUniques = unique(labels);
fprintf('=== REPARTITION DES CLASSES DANS semantic_label (0000304.npy) ===\n');
for i = 1:numel(classesUniques)
    cVal = classesUniques(i);
    cnt = sum(labels == cVal);
    rMean = mean(r(labels == cVal));
    fprintf('  Classe %d : %4d rayons (distance moyenne : %.2f m)\n', cVal, cnt, rMean);
end

%% 3. Definition de la verite terrain binaire (Obstacle vs Fond) dans la zone <= 10 m
% Classes structurelles de fond : {1, 2, 3} | Classes objets/obstacles : {7, 8, 9}
classesObstaclesGT = [7, 8, 9];
inZone = (r <= distMaxDetection);
gtObstacleMask = ismember(labels, classesObstaclesGT) & inZone;

fprintf('\nRayons dans la zone <= %.1f m : %d (dont %d rayons obstacles GT)\n\n', ...
    distMaxDetection, sum(inZone), sum(gtObstacleMask));

%% 4. Calcul des metriques (Precision, Rappel, F1-score) et mesure du temps
nMethods = numel(resSeg);
nRuns = 100; % repetitions pour stabiliser la mesure tic/toc

fprintf('=== TABLEAU COMPARATIF DES PERFORMANCES (0000304.npy) ===\n');
fprintf('%-30s | %-9s | %-9s | %-9s | %-10s\n', ...
    'Methode', 'Precision', 'Rappel', 'F1-score', 'Temps (ms)');
fprintf('-------------------------------------------------------------------------------\n');

precisions = zeros(nMethods, 1);
recalls    = zeros(nMethods, 1);
f1Scores   = zeros(nMethods, 1);
execTimes  = zeros(nMethods, 1);

for k = 1:nMethods
    % Masque des rayons appartenant aux obstacles retenus a la Phase 7
    cIds = resSeg(k).clusterIds;
    obsList = resSeg(k).obstacles;
    predMask = false(N, 1);

    % Retrouver les clusters retenus comme obstacles
    for c = 1:resSeg(k).nbValides
        idx = (cIds == c);
        Xc = resSeg(k).X(idx);
        Yc = resSeg(k).Y(idx);
        envergure = hypot(max(Xc) - min(Xc), max(Yc) - min(Yc));
        dMin = min(hypot(Xc, Yc));
        if (dMin <= distMaxDetection) && (envergure >= tailleMinObj) && (envergure <= tailleMaxObj)
            predMask(idx) = true;
        end
    end

    % Evaluation dans la zone de surveillance
    TP = sum(predMask & gtObstacleMask);
    FP = sum(predMask & ~gtObstacleMask & inZone);
    FN = sum(~predMask & gtObstacleMask);

    prec = TP / max(TP + FP, 1);
    rec  = TP / max(TP + FN, 1);
    f1   = 2 * (prec * rec) / max(prec + rec, eps);

    % Mesure du temps d'execution moyen (filtrage + XY + segmentation + detection)
    tic;
    for run = 1:nRuns
        switch k
            case 1 % Brut
                rf = r;
            case 2 % Moyenne glissante
                h = ones(5,1)/5;
                rf = filter(h, 1, [r; r(end); r(end)]);
                rf = rf(3:2+N);
            case 3 % Median
                rf = movmedian(r, 5);
            case 4 % FIR
                b = fir1(16, 0.15);
                rf = filtfilt(b, 1, r);
        end
        Xt = rf .* cos(anglesRad);
        Yt = rf .* sin(anglesRad);
        % Segmentation rapide
        dStep = hypot(diff(Xt), diff(Yt));
        grp = [1; 1 + cumsum(dStep > 0.35)];
    end
    tMeanMs = (toc / nRuns) * 1000;

    precisions(k) = prec;
    recalls(k)    = rec;
    f1Scores(k)   = f1;
    execTimes(k)  = tMeanMs;

    fprintf('%-30s | %8.2f%% | %8.2f%% | %8.2f%% | %8.3f ms\n', ...
        resSeg(k).nom, 100*prec, 100*rec, 100*f1, tMeanMs);
end

%% 5. Graphique comparatif des metriques
figure('Name', 'Phase 8 - Comparaison quantitative des filtres DSP', 'Color', 'w');
barData = [precisions, recalls, f1Scores] * 100;
bar(barData);
set(gca, 'XTickLabel', {'Brut', 'Moy. glissante', 'Median', 'FIR'});
ylabel('Score (%)');
ylim([0 110]);
grid on;
legend('Precision', 'Rappel', 'F1-score', 'Location', 'best');
title('Performance de detection d''obstacles selon le filtrage DSP (0000304.npy)');