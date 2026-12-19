%% VISUALISATION GLOBALE - PROJET LIDAR 2D (0000304.npy)
clc;
close all;

baseDir = 'D:\LIDAR_2D_PROJECT\MATLAB';

fRaw  = fullfile(baseDir, 'scan_0000304.mat');
fPre  = fullfile(baseDir, 'scan_0000304_pre.mat');
fFilt = fullfile(baseDir, 'scan_0000304_filtres.mat');
fSeg  = fullfile(baseDir, 'scan_0000304_seg.mat');
fDet  = fullfile(baseDir, 'scan_0000304_det.mat');

%% 1. Chargement des donnees disponibles
if ~exist(fRaw, 'file')
    error('Fichier introuvable : %s', fRaw);
end
sRaw = load(fRaw);
scanBrut = extraireChamp(sRaw, {'scan', 'r_raw', 'ranges', 'data'});
scanBrut = double(scanBrut(:));
N = numel(scanBrut);

if isfield(sRaw, 'anglesRad')
    anglesRad = double(sRaw.anglesRad(:));
else
    anglesRad = linspace(-135, 135, N)' * (pi / 180);
end
anglesDeg = anglesRad * (180 / pi);

scanPre = scanBrut;
if exist(fPre, 'file')
    sPre = load(fPre);
    valPre = extraireChamp(sPre, {'scan_pre', 'r_pre', 'scan', 'r'});
    if ~isempty(valPre), scanPre = double(valPre(:)); end
end

y_med = movmedian(scanPre, 5);
y_mov = [];
y_fir = [];
if exist(fFilt, 'file')
    sFilt = load(fFilt);
    vMed = extraireChamp(sFilt, {'y_med', 'r_med', 'med'});
    vMov = extraireChamp(sFilt, {'y_mov', 'r_mov', 'mov'});
    vFir = extraireChamp(sFilt, {'y_fir', 'r_fir', 'fir'});
    if ~isempty(vMed), y_med = double(vMed(:)); end
    if ~isempty(vMov), y_mov = double(vMov(:)); end
    if ~isempty(vFir), y_fir = double(vFir(:)); end
end

X = y_med .* cos(anglesRad);
Y = y_med .* sin(anglesRad);

rawIds = [];
if exist(fSeg, 'file')
    sSeg = load(fSeg);
    vIds = extraireChamp(sSeg, {'rawIds', 'segIds', 'labels', 'clusterIds'});
    if ~isempty(vIds), rawIds = vIds(:); end
end

obsMask = [];
if exist(fDet, 'file')
    sDet = load(fDet);
    vMask = extraireChamp(sDet, {'isObstaclePoint', 'obsMask', 'maskObstacles', 'inObstacle'});
    if ~isempty(vMask), obsMask = logical(vMask(:)); end
end

%% 2. Figure 1 : Comparaison des signaux 1D (Brut vs Filtres)
figure('Name', 'Visualisation 1 - Signaux LiDAR 1D', 'Color', 'w');
plot(anglesDeg, scanBrut, 'Color', [0.65 0.65 0.65], 'LineWidth', 0.9, 'DisplayName', 'Brut');
hold on;
plot(anglesDeg, y_med, 'b', 'LineWidth', 1.3, 'DisplayName', 'Median (M=5)');
if ~isempty(y_mov)
    plot(anglesDeg, y_mov, '--', 'LineWidth', 1.1, 'DisplayName', 'Moyenne glissante');
end
if ~isempty(y_fir)
    plot(anglesDeg, y_fir, ':', 'LineWidth', 1.3, 'DisplayName', 'FIR passe-bas');
end
grid on;
xlim([-135, 135]);
xlabel('Angle (degres)');
ylabel('Distance (m)');
title('Profil angulaire LiDAR 2D - Scan 0000304');
legend('Location', 'best');

%% 3. Figure 2 : Nuage de points XY et segmentation
figure('Name', 'Visualisation 2 - Cartesien XY et Segmentation', 'Color', 'w');
if ~isempty(rawIds)
    scatter(X, Y, 14, rawIds, 'filled');
    colormap(turbo);
    cb = colorbar;
    cb.Label.String = 'ID segment brut';
else
    scatter(X, Y, 14, 'b', 'filled');
end
hold on;
plot(0, 0, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y', 'DisplayName', 'Capteur LiDAR');

% Cercle de zone de surveillance (10 m)
thetaCircle = linspace(0, 2*pi, 200);
plot(10*cos(thetaCircle), 10*sin(thetaCircle), 'k--', 'LineWidth', 1.1, 'DisplayName', 'Rayon 10 m');

axis equal;
grid on;
xlabel('X (m)');
ylabel('Y (m)');
title('Projection cartesienne XY et segmentation geometrique');
legend('Location', 'best');

%% 4. Figure 3 : Obstacles detectes dans la zone de surveillance
figure('Name', 'Visualisation 3 - Obstacles detectes', 'Color', 'w');
plot(X, Y, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 8, 'DisplayName', 'Autres points');
hold on;
if ~isempty(obsMask) && numel(obsMask) == numel(X)
    plot(X(obsMask), Y(obsMask), 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r', 'DisplayName', 'Points obstacles');
end
plot(0, 0, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y', 'DisplayName', 'Capteur LiDAR');
plot(10*cos(thetaCircle), 10*sin(thetaCircle), 'k--', 'LineWidth', 1.1, 'DisplayName', 'Limite 10 m');

axis equal;
grid on;
xlabel('X (m)');
ylabel('Y (m)');
title('Detection finale des obstacles (Scan 0000304)');
legend('Location', 'best');

%% Fonction utilitaire locale
function val = extraireChamp(s, candidats)
    val = [];
    for k = 1:numel(candidats)
        nom = candidats{k};
        if isfield(s, nom)
            val = s.(nom);
            return;
        end
    end
end