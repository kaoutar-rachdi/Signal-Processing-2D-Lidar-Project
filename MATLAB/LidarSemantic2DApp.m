function LidarSemantic2DApp()
% LIDARSEMANTIC2DAPP Application MATLAB integrant toutes les etapes du projet :
% 1. exploration_dataset   2. import_scan         3. analyse_signal_brut
% 4. pretraitement         5. filtrage            6. segmentation
% 7. detection_obstacles   8. evaluation          9. etude_quantification_fpga
% 10. simulink_validation  11. visualisation & export
%
% - Entree : dossier de sequence contenant scans_lidar/ et optionnellement semantic_label/
% - Fichiers .mat : stockes dans le dossier "mat" (ex: D:\LIDAR_2D_PROJECT\mat\<seq>)
% - Figures (avec titre explicite) + CSV + TXT : stockes dans Resultats\<seq>

    defaultSeqDir = 'D:\LIDAR_2D_PROJECT\Dataset\2024-04-04-13-48-45';
    if ~exist(defaultSeqDir, 'dir')
        defaultSeqDir = pwd;
    end
    defaultMatRoot  = 'D:\LIDAR_2D_PROJECT\mat';
    defaultResRoot  = 'D:\LIDAR_2D_PROJECT\Resultats';
    defaultSimModel = 'D:\LIDAR_2D_PROJECT\Simulink\lidar_processing.slx';

    %% 1. Fenetre principale
    fig = uifigure( ...
        'Name', 'Pipeline Complet LiDAR 2D (11 Etapes) - mat & Resultats', ...
        'Position', [60, 45, 1320, 810]);

mainGrid = uigridlayout(fig, [2, 2]);
    mainGrid.RowHeight = {'1x', 135};
    mainGrid.ColumnWidth = {325, '1x'};
    mainGrid.Padding = [8, 8, 8, 8];
    mainGrid.RowSpacing = 6;
    mainGrid.ColumnSpacing = 8;

    %% 2. Panneau de controle (gauche)
    ctrlPanel = uipanel(mainGrid, 'Title', 'Sequence, Dossier mat & Parametres');
    ctrlPanel.Layout.Row = 1;
    ctrlPanel.Layout.Column = 1;

    gCtrl = uigridlayout(ctrlPanel, [15, 2]);
    gCtrl.RowHeight = {16, 22, 16, 22, 16, 22, 22, 22, 22, 22, 22, 20, 20, 30, '1x'};
    gCtrl.ColumnWidth = {'1x', 82};
    gCtrl.Padding = [6, 5, 6, 5];
    gCtrl.RowSpacing = 2;

    lblSeq = uilabel(gCtrl, 'Text', 'Dossier sequence :');
    lblSeq.Layout.Column = [1 2];
    txtSeqDir = uieditfield(gCtrl, 'text', 'Value', defaultSeqDir);
    txtSeqDir.Layout.Column = 1;
    btnBrowseSeq = uibutton(gCtrl, 'push', 'Text', 'Parcourir...');
    btnBrowseSeq.Layout.Column = 2;

    lblMat = uilabel(gCtrl, 'Text', 'Dossier fichiers .mat :');
    lblMat.Layout.Column = [1 2];
    txtMatRoot = uieditfield(gCtrl, 'text', 'Value', defaultMatRoot);
    txtMatRoot.Layout.Column = 1;
    btnBrowseMat = uibutton(gCtrl, 'push', 'Text', 'Dossier mat...');
    btnBrowseMat.Layout.Column = 2;

    lblOut = uilabel(gCtrl, 'Text', 'Dossier Resultats :');
    lblOut.Layout.Column = [1 2];
    txtOutRoot = uieditfield(gCtrl, 'text', 'Value', defaultResRoot);
    txtOutRoot.Layout.Column = 1;
    btnBrowseOut = uibutton(gCtrl, 'push', 'Text', 'Resultats...');
    btnBrowseOut.Layout.Column = 2;

    lblMode = uilabel(gCtrl, 'Text', 'Mode :');
    lblMode.Layout.Column = 1;
    ddMode = uidropdown(gCtrl, ...
        'Items', {'Un scan (par index)', 'Tous les scans de la sequence'}, ...
        'Value', 'Un scan (par index)');
    ddMode.Layout.Column = 2;

    lblIdx = uilabel(gCtrl, 'Text', 'Index scan (1..N) :');
    lblIdx.Layout.Column = 1;
    spnScanIdx = uispinner(gCtrl, 'Value', 305, 'Limits', [1, 1000000], 'Step', 1);
    spnScanIdx.Layout.Column = 2;

    lblSeuil = uilabel(gCtrl, 'Text', 'Seuil XY (m) :');
    lblSeuil.Layout.Column = 1;
    edtSeuil = uieditfield(gCtrl, 'numeric', 'Value', 0.35);
    edtSeuil.Layout.Column = 2;

    lblMinPts = uilabel(gCtrl, 'Text', 'Min pts / cluster :');
    lblMinPts.Layout.Column = 1;
    spnMinPts = uispinner(gCtrl, 'Value', 3, 'Limits', [1, 500], 'Step', 1);
    spnMinPts.Layout.Column = 2;

    lblRayon = uilabel(gCtrl, 'Text', 'Rayon obstacles (m) :');
    lblRayon.Layout.Column = 1;
    edtRayon = uieditfield(gCtrl, 'numeric', 'Value', 10.0);
    edtRayon.Layout.Column = 2;

    lblWL = uilabel(gCtrl, 'Text', 'Largeur mot WL :');
    lblWL.Layout.Column = 1;
    spnWL = uispinner(gCtrl, 'Value', 16, 'Limits', [6, 32], 'Step', 2);
    spnWL.Layout.Column = 2;

    lblFL = uilabel(gCtrl, 'Text', 'Bits frac. FL :');
    lblFL.Layout.Column = 1;
    spnFL = uispinner(gCtrl, 'Value', 10, 'Limits', [1, 28], 'Step', 1);
    spnFL.Layout.Column = 2;

    cbRunSimulink = uicheckbox(gCtrl, 'Text', '10. Simulink (lidar_processing.slx)', 'Value', false);
    cbRunSimulink.Layout.Column = [1 2];

    cbSaveAll = uicheckbox(gCtrl, 'Text', 'Enregistrer .mat, Figures, CSV & TXT', 'Value', true);
    cbSaveAll.Layout.Column = [1 2];

    btnRun = uibutton(gCtrl, 'push', ...
        'Text', 'EXECUTER TOUTES LES ETAPES', ...
        'BackgroundColor', [0.10, 0.44, 0.76], ...
        'FontColor', 'w', ...
        'FontWeight', 'bold');
    btnRun.Layout.Column = [1 2];

    lblStatus = uilabel(gCtrl, 'Text', 'Pret.', 'WordWrap', 'on');
    lblStatus.Layout.Column = [1 2];

    %% 3. Zone graphiques (droite : 2x2 agrandie)
    plotGrid = uigridlayout(mainGrid, [2, 2]);
    plotGrid.Layout.Row = 1;
    plotGrid.Layout.Column = 2;
    plotGrid.Padding = [2, 2, 2, 2];
    plotGrid.RowSpacing = 4;
    plotGrid.ColumnSpacing = 4;

    ax1D = uiaxes(plotGrid);
    title(ax1D, 'Analyse Signal Brut & Filtrage DSP 1D');
    xlabel(ax1D, 'Angle (deg)'); ylabel(ax1D, 'Distance (m)');
    grid(ax1D, 'on');

    axQuant = uiaxes(plotGrid);
    title(axQuant, 'Etude Quantification FPGA & Variations |dr|');
    xlabel(axQuant, 'Index echantillon'); ylabel(axQuant, 'Amplitude / Erreur');
    grid(axQuant, 'on');

    axSeg = uiaxes(plotGrid);
    title(axSeg, 'Segmentation Euclidienne XY');
    xlabel(axSeg, 'X (m)'); ylabel(axSeg, 'Y (m)');
    grid(axSeg, 'on'); axis(axSeg, 'equal');

    axObs = uiaxes(plotGrid);
    title(axObs, 'Detection d''Obstacles & Evaluation');
    xlabel(axObs, 'X (m)'); ylabel(axObs, 'Y (m)');
    grid(axObs, 'on'); axis(axObs, 'equal');

    %% 4. Journal complet des etapes (bas)
    logPanel = uipanel(mainGrid, 'Title', 'Journal des 11 Etapes & Resultats');
    logPanel.Layout.Row = 2;
    logPanel.Layout.Column = [1 2];

    logGrid = uigridlayout(logPanel, [1, 1]);
    logGrid.Padding = [4, 4, 4, 4];
    txtLog = uitextarea(logGrid, 'Editable', 'off', 'Value', { ...
        'Pret. Selectionnez un dossier de sequence contenant scans_lidar/ et semantic_label/ puis cliquez sur EXECUTER TOUTES LES ETAPES.' ...
    });

    %% Callbacks
    btnBrowseSeq.ButtonPushedFcn = @(~, ~) onPickFolder(txtSeqDir, 'Selectionnez le dossier de sequence');
    btnBrowseMat.ButtonPushedFcn = @(~, ~) onPickFolder(txtMatRoot, 'Selectionnez le dossier mat pour les fichiers .mat');
    btnBrowseOut.ButtonPushedFcn = @(~, ~) onPickFolder(txtOutRoot, 'Selectionnez le dossier Resultats');
    btnRun.ButtonPushedFcn       = @(~, ~) onRunAllSteps();

    function onPickFolder(targetField, dlgTitle)
        startP = targetField.Value;
        if ~exist(startP, 'dir')
            startP = pwd;
        end
        sel = uigetdir(startP, dlgTitle);
        if ~isequal(sel, 0)
            targetField.Value = sel;
        end
    end

    function logMsg(msg)
        vals = txtLog.Value;
        if ischar(vals), vals = {vals}; end
        vals{end+1, 1} = sprintf('[%s] %s', datestr(now, 'HH:MM:SS'), msg); %#ok<AGROW>
        txtLog.Value = vals;
        scroll(txtLog, 'bottom');
        drawnow;
    end

    function onRunAllSteps()
        seqDir  = strtrim(txtSeqDir.Value);
        matRoot = strtrim(txtMatRoot.Value);
        outRoot = strtrim(txtOutRoot.Value);

        if ~exist(seqDir, 'dir')
            uialert(fig, sprintf('Dossier de sequence introuvable :\n%s', seqDir), 'Erreur dossier');
            return;
        end

        btnRun.Enable = 'off';
        lblStatus.Text = 'Execution en cours...';
        drawnow;

        try
            %% ETAPE 1 : exploration_dataset
            [seqInfo, npyList, labelDir, hasLabelDir] = step1_explorationDataset(seqDir);
            nbTotalScans = numel(npyList);
            [~, seqName] = fileparts(seqDir);
            if isempty(seqName), seqName = 'sequence_lidar'; end

            matOutDir = fullfile(matRoot, seqName);
            outDir    = fullfile(outRoot, seqName);
            figOutDir = fullfile(outDir, 'Figures');
            if ~exist(matOutDir, 'dir'), mkdir(matOutDir); end
            if ~exist(outDir, 'dir'),    mkdir(outDir);    end
            if ~exist(figOutDir, 'dir'), mkdir(figOutDir); end

            if strcmp(ddMode.Value, 'Un scan (par index)')
                idxSel = min(max(1, round(spnScanIdx.Value)), nbTotalScans);
                runIndices = idxSel;
            else
                runIndices = 1:nbTotalScans;
            end

            seuilDist = double(edtSeuil.Value);
            minPts    = round(double(spnMinPts.Value));
            rayonMax  = double(edtRayon.Value);
            wl        = round(double(spnWL.Value));
            fl        = min(round(double(spnFL.Value)), wl - 1);
            runSim    = logical(cbRunSimulink.Value);
            saveAll   = logical(cbSaveAll.Value);

            logMsg(sprintf('[1. exploration_dataset] %s | scans=%d | semantic_label=%s | sous-dossiers=%d', ...
                seqName, nbTotalScans, string(hasLabelDir), seqInfo.nbSubDirs));
            logMsg(sprintf('Dossier .mat    : %s', matOutDir));
            logMsg(sprintf('Dossier Figures : %s', figOutDir));

            nRun = numel(runIndices);
            summaryRows = cell(nRun, 11);
            lastPack = struct();

            for k = 1:nRun
                idxF = runIndices(k);
                scanFile = fullfile(seqInfo.scanDir, npyList(idxF).name);
                [~, baseName, ~] = fileparts(npyList(idxF).name);

                % ETAPE 2 : import_scan
                [rRaw, anglesRad, anglesDeg, sensorName, lblVec] = step2_importScan(scanFile, labelDir, hasLabelDir, npyList(idxF).name);
                N = numel(rRaw);

                % ETAPE 3 : analyse_signal_brut
                statsBrut = step3_analyseSignalBrut(rRaw);

                % ETAPE 4 : pretraitement
                tStart = tic;
                [rPre, validMask, nbInvalid] = step4_pretraitement(rRaw);

                % ETAPE 5 : filtrage
                [yMov, yMed, yFir, dRaw, dMed] = step5_filtrage(rPre, rRaw);
                dspTimeMs = toc(tStart) * 1000;

                % ETAPE 6 : segmentation
                [X, Y, clusterIds, nbClusters] = step6_segmentation(yMed, anglesRad, seuilDist, minPts);

                % ETAPE 7 : detection_obstacles
                [obsMask, obsList, nbObs] = step7_detectionObstacles(X, Y, clusterIds, nbClusters, rayonMax);

                % ETAPE 8 : evaluation
                [precVal, recVal, f1Val, evalStr] = step8_evaluation(lblVec, obsMask, X, Y, rayonMax);

                % ETAPE 9 : etude_quantification_fpga
                [yMedQ, mseQ, satRatePct, errQuant] = step9_quantificationFPGA(yMed, wl, fl);

                summaryRows{k, 1}  = npyList(idxF).name;
                summaryRows{k, 2}  = N;
                summaryRows{k, 3}  = sensorName;
                summaryRows{k, 4}  = nbInvalid;
                summaryRows{k, 5}  = nbClusters;
                summaryRows{k, 6}  = nbObs;
                summaryRows{k, 7}  = round(dspTimeMs, 2);
                summaryRows{k, 8}  = round(mseQ, 6);
                summaryRows{k, 9}  = round(satRatePct, 3);
                summaryRows{k, 10} = precVal;
                summaryRows{k, 11} = f1Val;

                % Stockage des fichiers .mat dans le dossier "mat"
                if saveAll
                    save(fullfile(matOutDir, sprintf('%s_pre.mat', baseName)), ...
                        'rRaw', 'rPre', 'validMask', 'nbInvalid', 'anglesRad', 'anglesDeg', 'statsBrut');
                    save(fullfile(matOutDir, sprintf('%s_filtres.mat', baseName)), ...
                        'rPre', 'yMov', 'yMed', 'yFir', 'dRaw', 'dMed', 'dspTimeMs');
                    save(fullfile(matOutDir, sprintf('%s_seg.mat', baseName)), ...
                        'X', 'Y', 'clusterIds', 'nbClusters', 'seuilDist', 'minPts');
                    save(fullfile(matOutDir, sprintf('%s_det.mat', baseName)), ...
                        'X', 'Y', 'obsMask', 'obsList', 'nbObs', 'rayonMax', 'precVal', 'recVal', 'f1Val');
                    save(fullfile(matOutDir, sprintf('%s_pipeline.mat', baseName)), ...
                        'rRaw', 'rPre', 'yMov', 'yMed', 'yFir', 'yMedQ', 'errQuant', ...
                        'anglesRad', 'anglesDeg', 'X', 'Y', 'clusterIds', ...
                        'nbClusters', 'obsMask', 'obsList', 'nbObs', ...
                        'seuilDist', 'minPts', 'rayonMax', 'wl', 'fl', ...
                        'mseQ', 'satRatePct', 'precVal', 'recVal', 'f1Val', 'statsBrut');
                end

                lastPack = struct( ...
                    'name', npyList(idxF).name, 'baseName', baseName, ...
                    'rRaw', rRaw, 'rPre', rPre, 'yMov', yMov, 'yMed', yMed, 'yFir', yFir, ...
                    'yMedQ', yMedQ, 'errQuant', errQuant, 'dRaw', dRaw, 'dMed', dMed, ...
                    'anglesDeg', anglesDeg, 'X', X, 'Y', Y, ...
                    'clusterIds', clusterIds, 'nbClusters', nbClusters, ...
                    'obsMask', obsMask, 'obsList', obsList, 'nbObs', nbObs, ...
                    'rayonMax', rayonMax, 'sensorName', sensorName, ...
                    'statsBrut', statsBrut, 'nbInvalid', nbInvalid, ...
                    'dspTimeMs', dspTimeMs, 'mseQ', mseQ, 'satRatePct', satRatePct, ...
                    'evalStr', evalStr, 'precVal', precVal, 'recVal', recVal, 'f1Val', f1Val);

                if nRun == 1 || mod(k, 100) == 0 || k == nRun
                    logMsg(sprintf('[2..9] %s (%d/%d) | Inv=%d | Seg=%d | Obs=%d | %s | MSE_Q=%.2e', ...
                        npyList(idxF).name, k, nRun, nbInvalid, nbClusters, nbObs, evalStr, mseQ));
                end
            end

            %% ETAPE 11a : visualisation (titres explicites sur chaque graphique)
            t1 = sprintf('Filtrage DSP 1D (Brut, Moyenne, Median, FIR) - %s', lastPack.name);
            t2 = sprintf('Variations |dr| & Quantification FPGA [%d,%d] - %s', wl, fl, lastPack.name);
            t3 = sprintf('Segmentation Euclidienne XY (%.2fm, %d pts) - %s', seuilDist, minPts, lastPack.name);
            t4 = sprintf('Detection d''Obstacles (<= %.0fm, %d obs) - %s', rayonMax, lastPack.nbObs, lastPack.name);

            if ~isempty(fieldnames(lastPack))
                cla(ax1D); hold(ax1D, 'on');
                plot(ax1D, lastPack.anglesDeg, lastPack.rRaw, 'Color', [0.72 0.72 0.72], 'DisplayName', 'Brut');
                plot(ax1D, lastPack.anglesDeg, lastPack.yMov, 'g--', 'LineWidth', 1.0, 'DisplayName', 'Moyenne (5)');
                plot(ax1D, lastPack.anglesDeg, lastPack.yMed, 'b', 'LineWidth', 1.3, 'DisplayName', 'Median (5)');
                plot(ax1D, lastPack.anglesDeg, lastPack.yFir, 'r:', 'LineWidth', 1.3, 'DisplayName', 'FIR (16)');
                hold(ax1D, 'off');
                legend(ax1D, 'Location', 'best');
                title(ax1D, t1, 'Interpreter', 'none');

                cla(axQuant); hold(axQuant, 'on');
                plot(axQuant, lastPack.dRaw, 'Color', [0.75 0.75 0.75], 'DisplayName', '|\Delta r| brut');
                plot(axQuant, lastPack.dMed, 'b', 'LineWidth', 1.0, 'DisplayName', '|\Delta r| median');
                plot(axQuant, lastPack.errQuant, 'm', 'LineWidth', 1.0, 'DisplayName', '|Err Quant|');
                hold(axQuant, 'off');
                legend(axQuant, 'Location', 'best');
                title(axQuant, t2, 'Interpreter', 'none');

                cla(axSeg); hold(axSeg, 'on');
                vIdx = lastPack.clusterIds > 0;
                if any(vIdx)
                    scatter(axSeg, lastPack.X(vIdx), lastPack.Y(vIdx), 12, lastPack.clusterIds(vIdx), 'filled');
                end
                if any(~vIdx)
                    plot(axSeg, lastPack.X(~vIdx), lastPack.Y(~vIdx), 'kx', 'MarkerSize', 3);
                end
                plot(axSeg, 0, 0, 'kp', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
                hold(axSeg, 'off');
                axis(axSeg, 'equal');
                title(axSeg, t3, 'Interpreter', 'none');

                cla(axObs); hold(axObs, 'on');
                plot(axObs, lastPack.X, lastPack.Y, '.', 'Color', [0.72 0.72 0.72], 'MarkerSize', 7);
                if any(lastPack.obsMask)
                    plot(axObs, lastPack.X(lastPack.obsMask), lastPack.Y(lastPack.obsMask), ...
                        'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
                end
                th = linspace(0, 2*pi, 180);
                plot(axObs, lastPack.rayonMax*cos(th), lastPack.rayonMax*sin(th), 'k--');
                plot(axObs, 0, 0, 'kp', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
                hold(axObs, 'off');
                axis(axObs, 'equal');
                title(axObs, t4, 'Interpreter', 'none');
            end

            %% ETAPE 10 : simulink_validation (optionnel)
            simSummary = 'Non executee';
            if runSim
                simSummary = step10_simulinkValidation(defaultSimModel, lastPack.rRaw);
                logMsg(sprintf('[10. simulink_validation] %s', simSummary));
            end

            %% ETAPE 11b : Export .mat (dossier mat) + Figures/CSV/TXT (Resultats)
            tbl = cell2table(summaryRows, 'VariableNames', { ...
                'Fichier', 'NbPoints', 'Capteur', 'PtsInvalides', ...
                'NbClusters', 'NbObstacles', 'TempsDSP_ms', ...
                'MSE_Quant', 'TauxSat_pct', 'Precision', 'F1_Score'});

            if saveAll
                save(fullfile(matOutDir, sprintf('resume_%s.mat', seqName)), ...
                    'tbl', 'summaryRows', 'lastPack', 'seqInfo');
                writetable(tbl, fullfile(outDir, sprintf('resultats_%s.csv', seqName)));
                writeTextReport(fullfile(outDir, sprintf('rapport_%s.txt', seqName)), ...
                    seqName, lastPack, wl, fl, seuilDist, minPts, rayonMax, simSummary, nRun);

                if ~isempty(fieldnames(lastPack))
                    saveAxesFigure(ax1D,    figOutDir, sprintf('%s_01_Filtrage_DSP_1D', lastPack.baseName),        t1);
                    saveAxesFigure(axQuant, figOutDir, sprintf('%s_02_Variations_Quantification', lastPack.baseName), t2);
                    saveAxesFigure(axSeg,   figOutDir, sprintf('%s_03_Segmentation_XY', lastPack.baseName),          t3);
                    saveAxesFigure(axObs,   figOutDir, sprintf('%s_04_Detection_Obstacles', lastPack.baseName),     t4);
                end

                if nRun > 1
                    t5 = sprintf('Synthese Sequence : Obstacles par Scan - %s', seqName);
                    fSum = figure('Name', t5, 'Visible', 'off', 'Color', 'w');
                    axS = axes(fSum);
                    plot(axS, cell2mat(summaryRows(:, 6)), 'b.-', 'LineWidth', 1.2);
                    grid(axS, 'on');
                    xlabel(axS, 'Index du scan dans la sequence');
                    ylabel(axS, 'Nombre d''obstacles detectes');
                    title(axS, t5, 'Interpreter', 'none');
                    fBase5 = fullfile(figOutDir, sprintf('%s_05_Synthese_Obstacles_Sequence', seqName));
                    exportgraphics(axS, [fBase5 '.png'], 'Resolution', 150);
                    savefig(fSum, [fBase5 '.fig']);
                    close(fSum);
                end

                logMsg(sprintf('[11. visualisation & export] .mat -> %s | Resultats -> %s', matOutDir, outDir));
            end

            lblStatus.Text = sprintf('Termine (%d scan(s)).', nRun);
        catch ME
            lblStatus.Text = 'Erreur d''execution.';
            logMsg(['ERREUR : ' ME.message]);
            uialert(fig, ME.message, 'Erreur pipeline');
        end

        btnRun.Enable = 'on';
    end
end

%% --- Fonctions correspondant aux 11 etapes du dossier MATLAB ---

function [seqInfo, npyList, labelDir, hasLabelDir] = step1_explorationDataset(seqDir)
    scanDir = fullfile(seqDir, 'scans_lidar');
    if ~exist(scanDir, 'dir')
        error('Sous-dossier "scans_lidar" introuvable dans : %s', seqDir);
    end
    npyList = dir(fullfile(scanDir, '*.npy'));
    if isempty(npyList)
        error('Aucun fichier .npy trouve dans : %s', scanDir);
    end
    [~, ord] = sort({npyList.name});
    npyList = npyList(ord);

    labelDir = fullfile(seqDir, 'semantic_label');
    hasLabelDir = exist(labelDir, 'dir') > 0;

    items = dir(seqDir);
    subDirs = items([items.isdir] & ~ismember({items.name}, {'.', '..'}));
    seqInfo = struct('seqDir', seqDir, 'scanDir', scanDir, 'nbSubDirs', numel(subDirs));
end

function [rRaw, anglesRad, anglesDeg, sensorName, lblVec] = step2_importScan(scanFile, labelDir, hasLabelDir, fileName)
    rRaw = double(readNpyFile(scanFile));
    rRaw = rRaw(:);
    N = numel(rRaw);
    [anglesRad, sensorName] = inferAnglesAndSensor(N);
    anglesDeg = anglesRad * (180 / pi);

    lblVec = [];
    if hasLabelDir
        lblFile = fullfile(labelDir, fileName);
        if exist(lblFile, 'file')
            lblVec = readNpyFile(lblFile);
            lblVec = lblVec(:);
        end
    end
end

function statsBrut = step3_analyseSignalBrut(rRaw)
    statsBrut = struct( ...
        'nbPoints', numel(rRaw), ...
        'nbNaNInf', sum(isnan(rRaw) | isinf(rRaw)), ...
        'minVal', min(rRaw), ...
        'maxVal', max(rRaw), ...
        'meanVal', mean(rRaw), ...
        'medianVal', median(rRaw), ...
        'stdVal', std(rRaw));
end

function [rPre, validMask, nbInvalid] = step4_pretraitement(rRaw)
    rPre = rRaw;
    badMask = isnan(rPre) | isinf(rPre) | (rPre <= 0.02) | (rPre >= 60.0);
    nbInvalid = sum(badMask);
    validMask = ~badMask;
    if any(badMask)
        goodIdx = find(validMask);
        if isempty(goodIdx)
            rPre(:) = 1.0;
        else
            rPre(badMask) = interp1(goodIdx, rPre(goodIdx), find(badMask), 'nearest', 'extrap');
        end
    end
end

function [yMov, yMed, yFir, dRaw, dMed] = step5_filtrage(rPre, rRaw)
    yMov = movmean(rPre, 5);
    yMed = movmedian(rPre, 5);
    bFir = fir1(16, 0.15, 'low');
    yFir = filtfilt(bFir, 1, rPre);
    dRaw = abs(diff(rRaw));
    dMed = abs(diff(yMed));
end

function [X, Y, clusterIds, nbClusters] = step6_segmentation(yMed, anglesRad, seuilDist, minPts)
    X = yMed .* cos(anglesRad);
    Y = yMed .* sin(anglesRad);
    [clusterIds, nbClusters] = segmentEuclideanXY(X, Y, seuilDist, minPts);
end

function [obsMask, obsList, nbObs] = step7_detectionObstacles(X, Y, clusterIds, nbClusters, rayonMax)
    N = numel(X);
    obsMask = false(N, 1);
    obsList = struct('id', {}, 'nbPts', {}, 'dMin', {}, 'xc', {}, 'yc', {}, 'envergure', {});
    for c = 1:nbClusters
        mC = (clusterIds == c);
        Xc = X(mC); Yc = Y(mC);
        dMinC = min(hypot(Xc, Yc));
        envC = hypot(max(Xc) - min(Xc), max(Yc) - min(Yc));
        if (dMinC <= rayonMax) && (envC >= 0.08) && (envC <= 6.0)
            obsMask(mC) = true;
            obsList(end+1) = struct( ... %#ok<AGROW>
                'id', numel(obsList) + 1, ...
                'nbPts', sum(mC), ...
                'dMin', dMinC, ...
                'xc', mean(Xc), ...
                'yc', mean(Yc), ...
                'envergure', envC);
        end
    end
    nbObs = numel(obsList);
end

function [precVal, recVal, f1Val, evalStr] = step8_evaluation(lblVec, obsMask, X, Y, rayonMax)
    precVal = NaN; recVal = NaN; f1Val = NaN; evalStr = 'N/A';
    if ~isempty(lblVec) && (numel(lblVec) == numel(obsMask))
        gtObs = (lblVec >= 1) & (lblVec <= 8) & (hypot(X, Y) <= rayonMax);
        tp = sum(obsMask & gtObs);
        fp = sum(obsMask & ~gtObs);
        fn = sum(~obsMask & gtObs);
        precVal = tp / max(tp + fp, 1);
        recVal  = tp / max(tp + fn, 1);
        if (precVal + recVal) > 0
            f1Val = 2 * precVal * recVal / (precVal + recVal);
        else
            f1Val = 0;
        end
        evalStr = sprintf('F1=%.3f (P=%.2f,R=%.2f)', f1Val, precVal, recVal);
    end
end

function [qVal, mseQ, satPct, errQuant] = step9_quantificationFPGA(x, wl, fl)
    scale = 2^fl;
    qMin = -(2^(wl - 1)) / scale;
    qMax =  (2^(wl - 1) - 1) / scale;

    satMask = (x < qMin) | (x > qMax);
    clamped = min(max(x, qMin), qMax);
    qVal = round(clamped * scale) / scale;

    errQuant = abs(x - qVal);
    mseQ = mean(errQuant.^2);
    satPct = 100 * sum(satMask) / max(numel(x), 1);
end

function simSummary = step10_simulinkValidation(modelPath, rRaw)
    if ~exist(modelPath, 'file')
        simSummary = 'Modele lidar_processing.slx introuvable';
        return;
    end
    assignin('base', 'scan', rRaw);
    simInput.time = 0;
    simInput.signals.values = rRaw';
    simInput.signals.dimensions = numel(rRaw);
    assignin('base', 'simInput', simInput);

    [~, mName, ~] = fileparts(modelPath);
    if ~bdIsLoaded(mName)
        load_system(modelPath);
    end
    sim(mName, 'StopTime', '0', 'ReturnWorkspaceOutputs', 'on');
    simSummary = sprintf('Simulation OK (%s)', mName);
end

%% --- Fonctions utilitaires ---

function saveAxesFigure(srcAx, figOutDir, fileBaseName, figTitle)
    tmpFig = figure('Name', figTitle, 'Visible', 'off', 'Color', 'w', 'Position', [100, 100, 760, 520]);
    newAx = copyobj(srcAx, tmpFig);
    set(newAx, 'Units', 'normalized', 'Position', [0.11, 0.13, 0.84, 0.78]);
    title(newAx, figTitle, 'Interpreter', 'none');
    outBase = fullfile(figOutDir, fileBaseName);
    exportgraphics(newAx, [outBase '.png'], 'Resolution', 150);
    savefig(tmpFig, [outBase '.fig']);
    close(tmpFig);
end

function [anglesRad, sensorName] = inferAnglesAndSensor(N)
    switch N
        case 1081
            anglesRad = linspace(-135, 135, N)' * (pi / 180);
            sensorName = 'Hokuyo UTM-30LX-EW';
        case 811
            anglesRad = linspace(-135, 135, N)' * (pi / 180);
            sensorName = 'WLR-716';
        case 1972
            anglesRad = linspace(-180, 180, N)' * (pi / 180);
            sensorName = 'RPLIDAR-S2';
        otherwise
            anglesRad = linspace(-135, 135, N)' * (pi / 180);
            sensorName = sprintf('Scan %d pts', N);
    end
end

function [clusterIds, nbClusters] = segmentEuclideanXY(X, Y, seuilDist, minPts)
    N = numel(X);
    rawIds = ones(N, 1);
    curId = 1;
    for i = 2:N
        if hypot(X(i) - X(i-1), Y(i) - Y(i-1)) > seuilDist
            curId = curId + 1;
        end
        rawIds(i) = curId;
    end

    clusterIds = zeros(N, 1);
    validId = 0;
    for c = 1:curId
        m = (rawIds == c);
        if sum(m) >= minPts
            validId = validId + 1;
            clusterIds(m) = validId;
        end
    end
    nbClusters = validId;
end

function writeTextReport(txtPath, seqName, p, wl, fl, seuilDist, minPts, rayonMax, simSummary, nRun)
    fid = fopen(txtPath, 'w');
    if fid < 0, return; end
    cObj = onCleanup(@() fclose(fid));

    fprintf(fid, 'RAPPORT COMPLET PIPELINE LIDAR 2D - %s\n', seqName);
    fprintf(fid, 'Date : %s\n', char(datetime("now", "Format", "yyyy-MM-dd HH:mm:ss")));
    fprintf(fid, 'Scans traites : %d\n\n', nRun);
    fprintf(fid, '--- Dernier scan analyse : %s (%s) ---\n', p.name, p.sensorName);
    fprintf(fid, 'Points bruts : %d | NaN/Inf : %d | Hors bornes/invalides : %d\n', ...
        p.statsBrut.nbPoints, p.statsBrut.nbNaNInf, p.nbInvalid);
    fprintf(fid, 'Stats brut : min=%.3f m, max=%.3f m, moy=%.3f m, med=%.3f m, std=%.3f m\n', ...
        p.statsBrut.minVal, p.statsBrut.maxVal, p.statsBrut.meanVal, p.statsBrut.medianVal, p.statsBrut.stdVal);
    fprintf(fid, 'Temps filtrage DSP : %.2f ms\n', p.dspTimeMs);
    fprintf(fid, 'Segmentation (seuil=%.2f m, minPts=%d) : %d clusters valides\n', ...
        seuilDist, minPts, p.nbClusters);
    fprintf(fid, 'Obstacles detectes (rayon<=%.1f m) : %d\n', rayonMax, p.nbObs);
    for i = 1:numel(p.obsList)
        o = p.obsList(i);
        fprintf(fid, '  Obstacle #%d : pts=%d, dMin=%.2f m, centre=(%.2f, %.2f) m, env=%.2f m\n', ...
            o.id, o.nbPts, o.dMin, o.xc, o.yc, o.envergure);
    end
    fprintf(fid, 'Evaluation semantic_label : %s\n', p.evalStr);
    fprintf(fid, 'Quantification fixe [%d,%d] : MSE=%.6e, saturation=%.3f%%\n', ...
        wl, fl, p.mseQ, p.satRatePct);
    fprintf(fid, 'Validation Simulink : %s\n', simSummary);
end
function data = readNpyFile(filename)
    fid = fopen(filename, 'rb');
    if fid < 0
        error('Impossible d''ouvrir le fichier : %s', filename);
    end
    cleanupObj = onCleanup(@() fclose(fid));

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
    descrTok = regexp(headerStr, '''descr''\s*:\s*''([^'']+)''', 'tokens', 'once');
    fortranTok = regexp(headerStr, '''fortran_order''\s*:\s*(True|False)', 'tokens', 'once');
    shapeTok = regexp(headerStr, '''shape''\s*:\s*\(([^\)]*)\)', 'tokens', 'once');

    if isempty(descrTok) || isempty(fortranTok) || isempty(shapeTok)
        error('En-tete .npy illisible : %s', headerStr);
    end

    descr = descrTok{1};
    isFortran = strcmp(fortranTok{1}, 'True');
    shapeCell = regexp(strtrim(shapeTok{1}), '\d+', 'match');
    shape = cellfun(@str2double, shapeCell);
    if isempty(shape), shape = 1; end

    if strncmp(descr, '>', 1)
        machineFmt = 'b'; dtype = descr(2:end);
    elseif strncmp(descr, '<', 1) || strncmp(descr, '|', 1)
        machineFmt = 'l'; dtype = descr(2:end);
    else
        machineFmt = 'l'; dtype = descr;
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
            error('Type NumPy non pris en charge : %s', descr);
    end

    numElems = prod(shape);
    raw = fread(fid, numElems, [mType '=>' mType], 0, machineFmt);
    if numel(raw) ~= numElems
        error('Donnees incompletes dans %s', filename);
    end
    if strcmp(dtype, 'b1'), raw = logical(raw); end

    if isscalar(shape)
        data = reshape(raw, [shape, 1]);
    elseif isFortran
        data = reshape(raw, shape);
    else
        data = permute(reshape(raw, fliplr(shape)), numel(shape):-1:1);
    end
end