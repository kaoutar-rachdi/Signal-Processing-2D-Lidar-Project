%% PHASE 1 - EXPLORATION DU DATASET LIDAR 2D
clc;
clear;
close all;

%% 1. Selectionner le dossier Dataset (par defaut D:\LIDAR_2D_PROJECT\Dataset)
defaultDatasetDir = 'D:\LIDAR_2D_PROJECT\Dataset';
if exist(defaultDatasetDir, 'dir')
    datasetPath = uigetdir(defaultDatasetDir, 'Selectionnez le dossier Dataset');
else
    datasetPath = uigetdir('D:\', 'Selectionnez le dossier Dataset');
end

if isequal(datasetPath, 0)
    error('Aucun dossier selectionne.');
end

fprintf('Dossier dataset selectionne :\n  %s\n\n', datasetPath);

%% 2. Lister les sous-dossiers de premier niveau
items = dir(datasetPath);
subDirs = items([items.isdir] & ~ismember({items.name}, {'.', '..'}));
fprintf('Sous-dossiers de premier niveau (%d) :\n', numel(subDirs));
for k = 1:numel(subDirs)
    fprintf('  - %s\n', subDirs(k).name);
end

%% 3. Compter tous les fichiers .npy
allNpy = dir(fullfile(datasetPath, '**', '*.npy'));
fprintf('\nNombre total de fichiers .npy trouves : %d\n', numel(allNpy));

%% 4. Verifier la presence des modalites et la correspondance scans / labels
modalites = {'scans_lidar', 'semantic_label', 'intensities_lidar', 'positions', 'velocities'};
fprintf('\nEtat des modalites :\n');
for m = 1:numel(modalites)
    modName = modalites{m};
    found = dir(fullfile(datasetPath, '**', modName));
    found = found([found.isdir]);
    if isempty(found)
        fprintf('  [ABSENT]  %s\n', modName);
    else
        fprintf('  [PRESENT] %s (%d dossier(s))\n', modName, numel(found));
    end
end

scanDirs = dir(fullfile(datasetPath, '**', 'scans_lidar'));
scanDirs = scanDirs([scanDirs.isdir]);

fprintf('\nCorrespondance scans_lidar / semantic_label par sequence :\n');
if isempty(scanDirs)
    fprintf('  Aucun dossier scans_lidar trouve.\n');
else
    for k = 1:numel(scanDirs)
        sDir = fullfile(scanDirs(k).folder, scanDirs(k).name);
        seqRoot = fileparts(sDir);
        lDir = fullfile(seqRoot, 'semantic_label');

        sFiles = dir(fullfile(sDir, '*.npy'));
        sNames = {sFiles.name};

        if exist(lDir, 'dir')
            lFiles = dir(fullfile(lDir, '*.npy'));
            lNames = {lFiles.name};
            nbMatch = numel(intersect(sNames, lNames));
            fprintf('  Sequence : %s\n', seqRoot);
            fprintf('    scans_lidar : %d | semantic_label : %d | communs : %d\n', ...
                numel(sNames), numel(lNames), nbMatch);
        else
            fprintf('  Sequence : %s\n', seqRoot);
            fprintf('    scans_lidar : %d | semantic_label : dossier absent\n', numel(sNames));
        end
    end
end