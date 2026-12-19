%% PHASE 2 - IMPORTATION ET INSPECTION DU SCAN 0000304.NPY ET DE SON LABEL
clc;
clear;
close all;

%% 1. Verification de l'environnement MATLAB / Python optionnel
fprintf('=== ENVIRONNEMENT D''IMPORTATION ===\n');
fprintf('Mode       : Lecture native .npy MATLAB (sans dependance py.numpy)\n');
try
    pe = pyenv;
    fprintf('Python     : %s (%s)\n\n', pe.Version, pe.Status);
catch
    fprintf('Python     : non configure\n\n');
end

%% 2. Definition des chemins d'acces (lecture seule sur le dataset)
seqDir    = 'D:\LIDAR_2D_PROJECT\Dataset\2024-04-04-13-48-45';
scanPath  = fullfile(seqDir, 'scans_lidar', '0000304.npy');
labelPath = fullfile(seqDir, 'semantic_label', '0000304.npy');

if ~exist(scanPath, 'file')
    error('Fichier scan introuvable : %s', scanPath);
end

%% 3. Importation du scan LiDAR brut (entree future de la chaine DSP)
scan = double(loadNpyNative(scanPath));
scan = scan(:);

fprintf('=== INSPECTION DE LA VARIABLE : scan ===\n');
fprintf('Fichier source : %s\n', scanPath);
fprintf('Dimensions     : %s\n', mat2str(size(scan)));
fprintf('Type (class)   : %s\n', class(scan));
fprintf('Min / Max      : %.4f m / %.4f m\n', min(scan), max(scan));
fprintf('Valeurs NaN    : %d\n', sum(isnan(scan)));
fprintf('Valeurs Inf    : %d\n\n', sum(isinf(scan)));

%% 4. Importation de l'annotation semantique (verite terrain pour evaluation)
if exist(labelPath, 'file')
    labels = double(loadNpyNative(labelPath));
    labels = labels(:);

    fprintf('=== INSPECTION DE LA VARIABLE : labels ===\n');
    fprintf('Fichier source : %s\n', labelPath);
    fprintf('Dimensions     : %s\n', mat2str(size(labels)));
    fprintf('Type (class)   : %s\n', class(labels));
    fprintf('Classes uniques presentes : %s\n', mat2str(unique(labels)'));
else
    labels = [];
    fprintf('[INFO] Aucun fichier label trouve pour 0000304.npy.\n');
end

%% 5. Sauvegarde de la copie de travail .mat
outMatFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304.mat';
save(outMatFile, 'scan', 'labels', 'scanPath', 'labelPath');
fprintf('\nFichier sauvegarde : %s\n', outMatFile);

%% --- Fonction locale de lecture .npy ---
function data = loadNpyNative(filename)
    fid = fopen(filename, 'rb');
    if fid < 0
        error('Impossible d''ouvrir le fichier .npy : %s', filename);
    end
    cObj = onCleanup(@() fclose(fid));

    magic = fread(fid, [1, 6], 'uint8=>char');
    if ~strcmp(magic, sprintf('\x93NUMPY'))
        error('En-tete .npy invalide : %s', filename);
    end

    majorVer = fread(fid, 1, 'uint8');
    fread(fid, 1, 'uint8');

    if majorVer == 1
        headerLen = double(fread(fid, 1, 'uint16'));
    elseif majorVer == 2
        headerLen = double(fread(fid, 1, 'uint32'));
    else
        error('Version .npy non supportee : %d', majorVer);
    end

    headerStr = fread(fid, [1, headerLen], 'uint8=>char');
    descrTok   = regexp(headerStr, '''descr''\s*:\s*''([^'']+)''', 'tokens', 'once');
    fortranTok = regexp(headerStr, '''fortran_order''\s*:\s*(True|False)', 'tokens', 'once');
    shapeTok   = regexp(headerStr, '''shape''\s*:\s*\(([^\)]*)\)', 'tokens', 'once');

    if isempty(descrTok) || isempty(fortranTok) || isempty(shapeTok)
        error('En-tete .npy illisible dans : %s', filename);
    end

    descr     = descrTok{1};
    isFortran = strcmp(fortranTok{1}, 'True');
    shapeNums = cellfun(@str2double, regexp(strtrim(shapeTok{1}), '\d+', 'match'));
    if isempty(shapeNums)
        shapeNums = 1;
    end

    if strncmp(descr, '>', 1)
        machineFmt = 'b';
        dtype = descr(2:end);
    elseif strncmp(descr, '<', 1) || strncmp(descr, '|', 1)
        machineFmt = 'l';
        dtype = descr(2:end);
    else
        machineFmt = 'l';
        dtype = descr;
    end

    switch dtype
        case 'f4', mType = 'single';
        case 'f8', mType = 'double';
        case 'i1', mType = 'int8';
        case 'u1', mType = 'uint8';
        case 'i2', mType = 'int16';
        case 'u2', mType = 'uint16';
        case 'i4', mType = 'int32';
        case 'u4', mType = 'uint32';
        case 'i8', mType = 'int64';
        case 'u8', mType = 'uint64';
        case 'b1', mType = 'uint8';
        otherwise
            error('Type de donnees NumPy non supporte : %s', descr);
    end

    numElems = prod(shapeNums);
    raw = fread(fid, numElems, [mType '=>' mType], 0, machineFmt);
    if numel(raw) ~= numElems
        error('Lecture incomplete du fichier .npy : %s', filename);
    end
    if strcmp(dtype, 'b1')
        raw = logical(raw);
    end

    if isscalar(shapeNums)
        data = reshape(raw, [shapeNums, 1]);
    elseif isFortran
        data = reshape(raw, shapeNums);
    else
        data = permute(reshape(raw, fliplr(shapeNums)), numel(shapeNums):-1:1);
    end
end