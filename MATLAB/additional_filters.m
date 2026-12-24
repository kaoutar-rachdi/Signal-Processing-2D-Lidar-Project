%% FILTRES COMPLEMENTAIRES - ETUDE INDEPENDANTE (SCAN 0000304)
% Autonome : lit seulement scan_0000304.mat (scan brut + labels)
% et bruit_test.mat (bruit de test fixe, optionnel).
% Filtres : Butterworth IIR, Savitzky-Golay, Hampel,
%           SG par morceaux, Hampel + SG par morceaux.
% References : brut et median M=5.
clc; clear; close all;

%% 1. Donnees
dossier = fileparts(mfilename('fullpath'));
candidats = {fullfile(dossier, 'scan_0000304.mat'), 'D:\LIDAR_2D_PROJECT\MATLAB\scan_0000304.mat'};
matFile = '';
for k = 1:numel(candidats)
    if exist(candidats{k}, 'file')
        matFile = candidats{k};
        break;
    end
end
if isempty(matFile)
    error('scan_0000304.mat introuvable (placez-le a cote de ce script).');
end
S = load(matFile, 'scan', 'labels');
r = double(S.scan(:));
labels = double(S.labels(:));
N = numel(r);
anglesRad = deg2rad(linspace(-135, 135, N)');
anglesDeg = rad2deg(anglesRad);

%% 2. Scenario bruite
fBruit = fullfile(dossier, 'bruit_test.mat');
if exist(fBruit, 'file')
    B = load(fBruit, 'bruit');
    bruit = double(B.bruit(:));
else
    warning('bruit_test.mat absent : bruit regenere (resultats legerement differents).');
    rng(7);
    bruit = 0.02 * randn(N, 1);
    imp = rand(N, 1) < 0.01;
    nImp = sum(imp);
    bruit(imp) = bruit(imp) + (1 + 4 * rand(nImp, 1)) .* sign(randn(nImp, 1));
end
rBruite = max(r + bruit, 0.05);   % sigma = 2 cm + 1 % d'impulsions de 1 a 5 m

%% 3. Definition des filtres
filtres = {
    'Brut (reference)',               @(x) x
    'Median M=5 (reference)',         @(x) movmedian(x, 5)
    'Butterworth IIR (N=4, Wn=0.50)', @(x) filtreButter(x, 4, 0.50)
    'Butterworth IIR (N=4, Wn=0.30)', @(x) filtreButter(x, 4, 0.30)
    'Savitzky-Golay (F=5, K=2)',      @(x) sgLocal(x, 5, 2)
    'Savitzky-Golay (F=9, K=2)',      @(x) sgLocal(x, 9, 2)
    'Hampel (k=2, 3 sigma)',          @(x) hampelLocal(x, 2, 3)
    'SG par morceaux (F=7, K=2)',     @(x) sgParMorceaux(x, 7, 2, 0.5)
    'Hampel + SG par morceaux',       @(x) sgParMorceaux(hampelLocal(x, 2, 3), 7, 2, 0.5)
};
nF = size(filtres, 1);

scenarios = {r, 'Scan original'; rBruite, 'Scan bruite (sigma 2 cm + 1 % impulsions)'};
nRuns = 20;
res = struct();
for s = 1:2
    xin = scenarios{s, 1};
    fprintf('\n=== %s ===\n', scenarios{s, 2});
    fprintf('%-32s | %-6s | %-9s | %-9s | %-9s | %-9s | %-10s | %-9s\n', ...
        'Filtre', 'Grp>=3', 'Obstacles', 'Precision', 'Rappel', 'F1-score', 'RMSE (m)', 'Temps(ms)');
    fprintf('%s\n', repmat('-', 1, 118));
    for k = 1:nF
        f = filtres{k, 2};
        rf = f(xin);
        [nbGrp, nbObs, prec, rec, f1] = evaluerDetection(rf, r, labels, anglesRad);
        rmse = sqrt(mean((rf - r).^2));
        tic;
        for q = 1:nRuns
            f(xin);
        end
        tMs = toc / nRuns * 1000;
        res(s).nom{k, 1} = filtres{k, 1};
        res(s).rf(:, k) = rf;
        res(s).nbGrp(k, 1) = nbGrp;
        res(s).nbObs(k, 1) = nbObs;
        res(s).prec(k, 1) = 100 * prec;
        res(s).rec(k, 1) = 100 * rec;
        res(s).f1(k, 1) = 100 * f1;
        res(s).rmse(k, 1) = rmse;
        res(s).tMs(k, 1) = tMs;
        fprintf('%-32s | %6d | %9d | %8.2f%% | %8.2f%% | %8.2f%% | %10.4f | %9.3f\n', ...
            filtres{k, 1}, nbGrp, nbObs, 100*prec, 100*rec, 100*f1, rmse, tMs);
    end
end

%% 4. Figures
figure('Name', 'Filtres complementaires - zoom', 'Color', 'w');
idxZ = (anglesDeg >= -40) & (anglesDeg <= 100);
choix = [2 3 8 9];
couleurs = lines(numel(choix));
for s = 1:2
    subplot(1, 2, s);
    plot(anglesDeg(idxZ), scenarios{s, 1}(idxZ), '.', 'MarkerSize', 4, 'Color', [0.7 0.7 0.7]); hold on;
    for j = 1:numel(choix)
        plot(anglesDeg(idxZ), res(s).rf(idxZ, choix(j)), 'LineWidth', 1.1, 'Color', couleurs(j, :));
    end
    grid on;
    xlabel('Angle \theta (degres)'); ylabel('Distance r (m)');
    title([scenarios{s, 2} ' - zoom']);
    if s == 1
        legend([{'Entree'}; filtres(choix, 1)], 'Location', 'best');
    end
end

figure('Name', 'Filtres complementaires - performances', 'Color', 'w');
subplot(1, 2, 1);
bar([res(1).f1, res(2).f1]);
set(gca, 'XTick', 1:nF, 'XTickLabel', {'Brut','Median','But.50','But.30','SG5/2','SG9/2','Hampel','SGmorc','Hampel+SG'});
xtickangle(35); ylabel('F1-score (%)'); ylim([0 100]); grid on;
legend('Original', 'Bruite', 'Location', 'southwest'); title('Detection d''obstacles (F1-score)');
subplot(1, 2, 2);
bar([max(res(1).rmse, 1e-4), res(2).rmse]);
set(gca, 'YScale', 'log', 'XTick', 1:nF, 'XTickLabel', {'Brut','Median','But.50','But.30','SG5/2','SG9/2','Hampel','SGmorc','Hampel+SG'});
xtickangle(35); ylabel('RMSE vs scan propre (m)'); grid on;
legend('Original', 'Bruite', 'Location', 'southeast'); title('Fidelite au signal propre');

figure('Name', 'Butterworth - reponse frequentielle', 'Color', 'w');
hold on;
for Wn = [0.50 0.30]
    [bb, aa] = butter(4, Wn);
    [h, w] = freqz(bb, aa, 1024);
    plot(w / pi * 2, 20 * log10(abs(h) + eps), 'LineWidth', 1.2, 'DisplayName', sprintf('N=4, Wn=%.2f', Wn));
end
grid on; xlim([0 2]); ylim([-80 5]);
xlabel('Frequence spatiale (cycles/degre)'); ylabel('Gain (dB)');
title('Butterworth IIR : reponse en amplitude (un passage)'); legend('Location', 'best');

%% 5. Sauvegarde (dans le dossier du script)
noms = filtres(:, 1);
save(fullfile(dossier, 'resultats_filtres_complementaires.mat'), 'res', 'noms');

%% ===== Fonctions locales =====
function y = filtreButter(x, ordre, Wn)
    [b, a] = butter(ordre, Wn);
    y = filtfilt(b, a, x(:));
end

function y = hampelLocal(x, k, ns)
    x = x(:); n = numel(x); y = x;
    for i = 1:n
        w = x(max(1, i-k):min(n, i+k));
        m = median(w);
        s = 1.4826 * median(abs(w - m));
        if abs(x(i) - m) > ns * s
            y(i) = m;
        end
    end
end

function y = sgLocal(x, F, K)
    x = x(:); n = numel(x); y = x;
    if mod(F, 2) == 0, F = F - 1; end
    if F > n
        F = n;
        if mod(F, 2) == 0, F = F - 1; end
    end
    if n < K + 1 || F < K + 1
        return;
    end
    h = (F - 1) / 2;
    for i = 1:n
        s = min(max(i - h, 1), n - F + 1);
        idx = (s:s+F-1)';
        c = polyfit(idx - i, x(idx), K);
        y(i) = c(end);
    end
end

function y = sgParMorceaux(x, F, K, seuil)
    x = x(:);
    cut = find(abs(diff(x)) > seuil) + 1;
    b = [1; cut(:); numel(x) + 1];
    y = x;
    for j = 1:numel(b) - 1
        seg = (b(j):b(j+1)-1)';
        y(seg) = sgLocal(x(seg), F, K);
    end
end

function [ids, nbValides] = segmenter(X, Y, seuil, minPts)
    N = numel(X);
    rawIds = ones(N, 1);
    cur = 1;
    for i = 2:N
        if hypot(X(i) - X(i-1), Y(i) - Y(i-1)) > seuil
            cur = cur + 1;
        end
        rawIds(i) = cur;
    end
    ids = zeros(N, 1);
    nbValides = 0;
    for c = 1:cur
        idx = (rawIds == c);
        if sum(idx) >= minPts
            nbValides = nbValides + 1;
            ids(idx) = nbValides;
        end
    end
end

function [nbValides, nbObs, prec, rec, f1] = evaluerDetection(rf, rRef, labels, anglesRad)
    X = rf .* cos(anglesRad);
    Y = rf .* sin(anglesRad);
    [ids, nbValides] = segmenter(X, Y, 0.35, 3);
    pred = false(numel(rf), 1);
    nbObs = 0;
    for c = 1:nbValides
        idx = (ids == c);
        Xc = X(idx); Yc = Y(idx);
        env = hypot(max(Xc) - min(Xc), max(Yc) - min(Yc));
        dMin = min(hypot(Xc, Yc));
        if (dMin <= 10.0) && (env >= 0.08) && (env <= 6.0)
            pred(idx) = true;
            nbObs = nbObs + 1;
        end
    end
    inZone = (rRef <= 10.0);
    gt = ismember(labels, [7 8 9]) & inZone;
    TP = sum(pred & gt);
    FP = sum(pred & ~gt & inZone);
    FN = sum(~pred & gt);
    prec = TP / max(TP + FP, 1);
    rec  = TP / max(TP + FN, 1);
    f1   = 2 * prec * rec / max(prec + rec, eps);
end