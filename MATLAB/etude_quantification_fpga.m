%% PHASE 10 - ETUDE QUANTIFICATION VIRGULE FIXE & PERSPECTIVE FPGA (+ EXPORT HEX/MEM)
clc;
clear;
close all;

%% 0. Creation de l'arborescence FPGA si absente
baseFpga = 'D:\LIDAR_2D_PROJECT\fpga';
subDirs  = {'vectors', 'rtl', 'tb', 'sim'};
for k = 1:numel(subDirs)
    dPath = fullfile(baseFpga, subDirs{k});
    if ~exist(dPath, 'dir')
        mkdir(dPath);
    end
end
vecDir = fullfile(baseFpga, 'vectors');

%% 1. Charger le signal filtre de reference (Filtre median M=5 sur 0000304.npy)
filtFile = 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304_filtres.mat';
if ~exist(filtFile, 'file')
    error('Fichier %s introuvable. Executez d''abord le filtrage.', filtFile);
end
Sfilt = load(filtFile);

if isfield(Sfilt, 'y_med')
    r_ref = double(Sfilt.y_med(:));
else
    error('Variable y_med introuvable dans %s.', filtFile);
end

% Signal d'entree pour le testbench RTL (si disponible dans le .mat, sinon repli sur y_med)
if isfield(Sfilt, 'x_for_fir')
    r_raw_ref = double(Sfilt.x_for_fir(:));
elseif isfield(Sfilt, 'r_raw')
    r_raw_ref = double(Sfilt.r_raw(:));
else
    r_raw_ref = r_ref;
end

%% 2. Formats virgule fixe testes (signes : [WL, FL])
formats = [
    16, 10;  % Q5.10 (plage ~ [-16, +16) m, resolution ~ 0.00098 m)
    16,  8;  % Q7.8  (plage ~ [-64, +64) m, resolution ~ 0.0039 m)
    12,  6;  % Q5.6  (plage ~ [-16, +16) m, resolution ~ 0.0156 m)
     8,  4   % Q3.4  (plage ~ [-4, +4) m -> risque de saturation)
];

hasFi = (exist('fi', 'file') == 2);

fprintf('=== ETUDE DE QUANTIFICATION EN VIRGULE FIXE (REFERENCE MEDIAN DOUBLE) ===\n');
fprintf('%-14s | %-12s | %-12s | %-10s\n', ...
    'Format (WL,FL)', 'Erreur Max(m)', 'RMSE (m)', 'Sat (%)');
fprintf('-------------------------------------------------------------------\n');

nFmt = size(formats, 1);
errMaxList = zeros(nFmt, 1);
rmseList   = zeros(nFmt, 1);
satPctList = zeros(nFmt, 1);
labelsFmt  = cell(nFmt, 1);
results    = repmat(struct('wl',0,'fl',0,'qVal',[],'rawWords',[],'errMax',0,'rmse',0,'satPct',0), nFmt, 1);

for i = 1:nFmt
    wl = formats(i, 1);
    fl = formats(i, 2);
    labelsFmt{i} = sprintf('(%d,%d)', wl, fl);

    [r_q, rawWords, satPct, errMax, rmse] = quantizeSignedFixed(r_ref, wl, fl, hasFi);

    results(i).wl       = wl;
    results(i).fl       = fl;
    results(i).qVal     = r_q;
    results(i).rawWords = rawWords;
    results(i).errMax   = errMax;
    results(i).rmse     = rmse;
    results(i).satPct   = satPct;

    errMaxList(i) = errMax;
    rmseList(i)   = rmse;
    satPctList(i) = satPct;

    fprintf('%-14s | %10.5f m | %10.5f m | %8.2f%%\n', ...
        sprintf('WL=%2d, FL=%2d', wl, fl), errMax, rmse, satPct);

    % Export .hex et .mem de la reference y_med quantifiee
    baseName = sprintf('scan_0000304_ymed_q%d_%d', wl, fl);
    writeHexMemFiles(fullfile(vecDir, [baseName '.hex']), ...
                     fullfile(vecDir, [baseName '.mem']), rawWords, wl);
end

% Export du stimulus d'entree au format retenu (16, 10) pour le testbench Verilog
[~, rawInputWords] = quantizeSignedFixed(r_raw_ref, 16, 10, hasFi);
writeHexMemFiles(fullfile(vecDir, 'scan_0000304_r_raw_q16_10.hex'), ...
                 fullfile(vecDir, 'scan_0000304_r_raw_q16_10.mem'), rawInputWords, 16);

%% 3. Visualisation de l'impact de la quantification
figure('Name', 'Phase 10 - Quantification virgule fixe et perspective FPGA', 'Color', 'w');

subplot(1, 2, 1);
bar(categorical(labelsFmt), rmseList);
ylabel('RMSE (m)');
xlabel('Format virgule fixe (WL, FL)');
title('Erreur quadratique moyenne (RMSE)');
grid on;

subplot(1, 2, 2);
bar(categorical(labelsFmt), satPctList);
ylabel('Taux de saturation (%)');
xlabel('Format virgule fixe (WL, FL)');
title('Pourcentage de points satures');
grid on;

%% 4. Sauvegarde MATLAB & synthese FPGA
matDir = 'D:\LIDAR_2D_PROJECT\mat';
if ~exist(matDir, 'dir'), mkdir(matDir); end
save(fullfile(matDir, 'scan_0000304_fpga_quant.mat'), 'results', 'r_ref', 'r_raw_ref');

fprintf('\nVecteurs FPGA exportes dans : %s\n', vecDir);
fprintf('Nombre d''echantillons exportes : %d\n', numel(rawInputWords));

fprintf('\n=== PERSPECTIVE MATERIELLE FPGA (SYNTHESE D''ARCHITECTURE) ===\n');
fprintf('- Filtre median (fenetre M=5) : fenetre glissante de 5 echantillons + tri local.\n');
fprintf('  Avantage FPGA : pas de multiplicateurs MAC ; pipeline simple sur registre a decalage.\n');
fprintf('- Filtre FIR (ordre N=16)       : 17 coefficients -> 17 multiplications + additions.\n');
fprintf('  Contrainte FPGA : consomme des blocs DSP/multiplieurs et exige un dimensionnement\n');
fprintf('  soigneux de la largeur de bus (WL, FL) pour eviter debordement et bruit de troncature.\n');

%% Fonctions locales
function [r_q, rawWords, satPct, errMax, rmse] = quantizeSignedFixed(x, wl, fl, hasFi)
    qStep = 2^(-fl);
    vMin  = -2^(wl - fl - 1);
    vMax  =  2^(wl - fl - 1) - qStep;

    if hasFi
        T = numerictype(1, wl, fl);
        F = fimath('RoundingMethod', 'Floor', 'OverflowAction', 'Saturate');
        fiObj = fi(x, T, F);
        r_q = double(fiObj);
    else
        r_q = min(max(floor(x / qStep) * qStep, vMin), vMax);
    end

    scaled = round(r_q / qStep);
    modVal = 2^wl;
    rawWords = mod(scaled, modVal);

    satMask = (x < vMin) | (x > vMax);
    satPct  = 100 * mean(satMask);
    errMax  = max(abs(r_q - x));
    rmse    = sqrt(mean((r_q - x).^2));
end

function writeHexMemFiles(hexPath, memPath, words, wl)
    nHexDigits = ceil(wl / 4);
    fmtSpec = sprintf('%%0%dX\n', nHexDigits);

    fidHex = fopen(hexPath, 'w');
    fidMem = fopen(memPath, 'w');
    if fidHex < 0 || fidMem < 0
        if fidHex > 0, fclose(fidHex); end
        if fidMem > 0, fclose(fidMem); end
        error('Impossible d''ouvrir %s ou %s en ecriture.', hexPath, memPath);
    end
    cleanupObj = onCleanup(@() closeFiles([fidHex, fidMem]));

    for k = 1:numel(words)
        lineStr = sprintf(fmtSpec, uint64(words(k)));
        fprintf(fidHex, '%s', lineStr);
        fprintf(fidMem, '%s', lineStr);
    end
end

function closeFiles(fids)
    for f = fids
        if f > 0
            fclose(f);
        end
    end
end