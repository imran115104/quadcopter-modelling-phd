%% Module 02: Rotor Propulsion, Statistical SysID, Dynamic LiPo & Design Pareto
% Reproduces and extends Chapters 3-4 of Dr. Ma Mohin's "Mathematical
% Modelling of Drones for Beginners" (2026) with three PhD-level numerical
% experiments using Statistics and Machine Learning Toolbox, Optimization
% Toolbox (fmincon), and ODE45 with event detection:
%   Experiment A: Thrust-stand System ID (OLS, WLS, unconstrained fitlm,
%                 calibration/validation split, leave-one-out sensitivity)
%   Experiment B: Static vs. Dynamic ODE45 LiPo voltage-sag endurance
%                 across Standard/Thermal builds, climb rates, and R_int
%   Experiment C: Constrained fmincon payload optimization & Endurance vs.
%                 Gust-Sensitivity (1/m) Pareto frontier linking Module 1 & 2

%% 1. Environment, Paths & Colorblind-Safe Okabe-Ito Palette
scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end

figDir = fullfile(scriptDir, "figures");
if ~exist(figDir, "dir")
    mkdir(figDir);
end

close all;

oiBlue = [0.000, 0.447, 0.698];       % #0072B2
oiVermillion = [0.835, 0.369, 0.000]; % #D55E00
oiGreen = [0.000, 0.620, 0.451];      % #009E73
oiOrange = [0.902, 0.624, 0.000];     % #E69F00
oiSky = [0.337, 0.706, 0.914];        % #56B4E9
oiPurple = [0.800, 0.475, 0.655];     % #CC79A7
oiBlack = [0.102, 0.102, 0.102];
oiGrey = [0.550, 0.550, 0.550];

pStd = drone.params("standard");
pThm = drone.params("thermal");

%% 2. Experiment A — Statistical System ID & Validation Split (Ch. 3)
rpmData = [1000; 1500; 2000; 2500; 3000; 3500; 4000];
thrustG = [21; 44; 82; 125; 183; 245; 324];
omegaData = rpmData*(2*pi/60);
w2Data = omegaData.^2;
TData = (thrustG/1000)*pStd.g;

% (i) Zero-intercept OLS
mdlOLS = fitlm(w2Data, TData, Intercept=false);
kf_ols = mdlOLS.Coefficients.Estimate(1);
ci_ols = coefCI(mdlOLS, 0.05);
res_ols = mdlOLS.Residuals.Raw;
rmse_ols = mdlOLS.RMSE;

% (ii) Heteroscedastic WLS (w_k = 1 / omega_k^4 -> constant relative error)
weightsWLS = 1./(omegaData.^4);
mdlWLS = fitlm(w2Data, TData, Intercept=false, Weights=weightsWLS);
kf_wls = mdlWLS.Coefficients.Estimate(1);
ci_wls = coefCI(mdlWLS, 0.05);
res_wls = TData - kf_wls*w2Data;
rmse_wls = sqrt(mean(res_wls.^2));

% (iii) Unconstrained fitlm (T = k0 + kf*omega^2)
mdlFree = fitlm(w2Data, TData);
k0_free = mdlFree.Coefficients.Estimate(1);
kf_free = mdlFree.Coefficients.Estimate(2);
ci_free = coefCI(mdlFree, 0.05);
pVal_k0 = mdlFree.Coefficients.pValue(1);

% Calibration-vs-Validation split (train on first 5 points, predict 3500 & 4000 rpm)
trainIdx = 1:5;
valIdx = 6:7;
mdlCalOLS = fitlm(w2Data(trainIdx), TData(trainIdx), Intercept=false);
mdlCalWLS = fitlm(w2Data(trainIdx), TData(trainIdx), Intercept=false, ...
    Weights=weightsWLS(trainIdx));
kf_cal_ols = mdlCalOLS.Coefficients.Estimate(1);
kf_cal_wls = mdlCalWLS.Coefficients.Estimate(1);

predValOLS = kf_cal_ols*w2Data(valIdx);
predValWLS = kf_cal_wls*w2Data(valIdx);
rmse_oos_ols = sqrt(mean((TData(valIdx) - predValOLS).^2));
rmse_oos_wls = sqrt(mean((TData(valIdx) - predValWLS).^2));

% Leave-one-out sensitivity (removing highest-leverage point: 4000 rpm)
looIdx = 1:6;
mdlLooOLS = fitlm(w2Data(looIdx), TData(looIdx), Intercept=false);
mdlLooWLS = fitlm(w2Data(looIdx), TData(looIdx), Intercept=false, ...
    Weights=weightsWLS(looIdx));
kf_loo_ols = mdlLooOLS.Coefficients.Estimate(1);
kf_loo_wls = mdlLooWLS.Coefficients.Estimate(1);
ci_loo_ols = coefCI(mdlLooOLS, 0.05);
shift_loo_ols_pct = 100*(kf_loo_ols - kf_ols)/kf_ols;
shift_loo_wls_pct = 100*(kf_loo_wls - kf_wls)/kf_wls;

% Worked Ex. 3.1 & Ch. 3 Stage 5 pure-yaw check
rotHover = drone.rotor_model(sqrt(pStd.W/(4*pStd.kf)), pStd, omega_13=330.0);

fprintf("============================================================================================\n");
fprintf("EXPERIMENT A: STATISTICAL ROTOR SYSTEM ID & VALIDATION (CHAPTER 3)\n");
fprintf("============================================================================================\n");
fprintf("Worked Ex. 3.1: T_max_rotor = %.4f N | kf_datasheet = %.4e | omega_h = %.2f rad/s | TWR = %.2f\n", ...
    rotHover.T_max_rotor, rotHover.kf_datasheet, rotHover.omega_h, rotHover.TWR);
fprintf("Ch. 3 Stage 5 Yaw Trim (w1,3 = 330.0 rad/s): w2,4 = %.2f rad/s | T_tot = %.4f N | Q_net = %.4e N*m\n\n", ...
    rotHover.yaw_trim.omega_24, rotHover.yaw_trim.T_total, rotHover.yaw_trim.Q_net);

fprintf("%-28s  %13s  %29s  %11s\n", "Estimator", "kf [N*s^2/r^2]", "95% Confidence Interval", "RMSE [mN]");
fprintf("%s\n", repmat('-', 1, 88));
fprintf("%-28s  %13.6e  [%12.5e, %12.5e]  %11.2f\n", ...
    "Zero-Intercept OLS", kf_ols, ci_ols(1, 1), ci_ols(1, 2), 1e3*rmse_ols);
fprintf("%-28s  %13.6e  [%12.5e, %12.5e]  %11.2f\n", ...
    "Heteroscedastic WLS (1/w^4)", kf_wls, ci_wls(1, 1), ci_wls(1, 2), 1e3*rmse_wls);
fprintf("%-28s  %13.6e  [%12.5e, %12.5e]  %11.2f\n", ...
    "Unconstrained OLS (k0+kf*w^2)", kf_free, ci_free(2, 1), ci_free(2, 2), 1e3*mdlFree.RMSE);
fprintf("%-28s  %13.6e  [%12.5e, %12.5e]  %11.2f\n", ...
    "LOO OLS (excl. 4000 rpm)", kf_loo_ols, ci_loo_ols(1, 1), ci_loo_ols(1, 2), 1e3*mdlLooOLS.RMSE);
fprintf("\nUnconstrained intercept k0 = %+.4f N, 95%% CI [%+.4f, %+.4f] N, p-value (H0: k0=0) = %.4f\n", ...
    k0_free, ci_free(1, 1), ci_free(1, 2), pVal_k0);
fprintf("Cal/Val Split (train 1000-3000, test 3500-4000 rpm):\n");
fprintf("  OLS kf_cal = %.6e -> OOS RMSE = %.2f mN (pred: %.3f, %.3f N vs meas: %.3f, %.3f N)\n", ...
    kf_cal_ols, 1e3*rmse_oos_ols, predValOLS(1), predValOLS(2), TData(6), TData(7));
fprintf("  WLS kf_cal = %.6e -> OOS RMSE = %.2f mN (pred: %.3f, %.3f N vs meas: %.3f, %.3f N)\n", ...
    kf_cal_wls, 1e3*rmse_oos_wls, predValWLS(1), predValWLS(2), TData(6), TData(7));
fprintf("LOO Sensitivity (drop 4000 rpm): OLS shift = %+.3f%%, WLS shift = %+.3f%%\n\n", ...
    shift_loo_ols_pct, shift_loo_wls_pct);

%% 3. Experiment B — Static vs. Dynamic Voltage-Sag Endurance (Ch. 4)
pwrStd0 = drone.momentum_power(pStd.W, pStd, v_c=0);
pwrThm0 = drone.momentum_power(pThm.W, pThm, v_c=0);
pwrStd2 = drone.momentum_power(pStd.W, pStd, v_c=2.0);
thermalLossPct = 100*(1 - pwrThm0.t_static_min/pwrStd0.t_static_min);

fprintf("============================================================================================\n");
fprintf("EXPERIMENT B: STATIC VS. DYNAMIC ODE45 LIPO VOLTAGE-SAG ENDURANCE (CHAPTER 4)\n");
fprintf("============================================================================================\n");
fprintf("Worked Ex. 4.1 (Std Hover): v_h = %.4f m/s | P_ideal = %.4f W | P_elec = %.4f W | t_stat = %.4f min | I = %.4f A\n", ...
    pwrStd0.v_h, pwrStd0.P_ideal, pwrStd0.P_elec, pwrStd0.t_static_min, pwrStd0.I_ideal);
fprintf("Thermal Hover (0.90 kg):    t_stat = %.4f min | Endurance loss = %.4f%% | Max extra (TWR>=1.5) = %.2f kg\n", ...
    pwrThm0.t_static_min, thermalLossPct, pStd.T_max/(1.50*pStd.g) - pStd.m);
fprintf("Glauert Climb (vc = 2 m/s): v_i = %.4f m/s | P_ideal = %.4f W | P_elec = %.4f W | Mult = %.4fx\n\n", ...
    pwrStd2.v_i, pwrStd2.P_ideal, pwrStd2.P_elec, pwrStd2.climb_multiplier);

vcList = [0.0, 1.0, 2.0];
rIntList = [0.02, 0.05, 0.10];
buildNames = ["Standard (0.75 kg)", "Thermal  (0.90 kg)"];
buildParams = {pStd, pThm};

fprintf("%-19s  %5s  %7s  %8s  %8s  %7s  %7s  %7s  %-15s\n", ...
    "Build", "v_c", "R_cell", "t_stat", "t_dyn", "Loss", "P_joule", "V_end", "Stop Reason");
fprintf("%s\n", repmat('-', 1, 96));

% Store hover trajectories for Figure 5
simHoverStd = cell(1, numel(rIntList));
simHoverThm = cell(1, numel(rIntList));
jouleStdVc = zeros(numel(vcList), numel(rIntList));
jouleThmVc = zeros(numel(vcList), numel(rIntList));
pElecStdVc = zeros(1, numel(vcList));
pElecThmVc = zeros(1, numel(vcList));

for bIdx = 1:2
    pCur = buildParams{bIdx};
    for vIdx = 1:numel(vcList)
        vc = vcList(vIdx);
        for rIdx = 1:numel(rIntList)
            rCell = rIntList(rIdx);
            simCur = drone.simulate_lipo_discharge(pCur.W, pCur, ...
                v_c=vc, n_cells=3, Q_Ah=2.2, R_int_cell=rCell);
            fprintf("%-19s  %5.1f  %7.3f  %8.2f  %8.2f  %6.1f%%  %6.2fW  %6.2fV  %-15s\n", ...
                buildNames(bIdx), vc, rCell, simCur.t_static_min, simCur.t_end_min, ...
                simCur.endurance_loss_pct, simCur.P_joule_mean, simCur.V_term_end_cell, ...
                simCur.stop_reason);

            if vIdx == 1
                if bIdx == 1
                    simHoverStd{rIdx} = simCur;
                else
                    simHoverThm{rIdx} = simCur;
                end
            end
            if bIdx == 1
                jouleStdVc(vIdx, rIdx) = simCur.P_joule_mean;
                pElecStdVc(vIdx) = simCur.P_elec;
            else
                jouleThmVc(vIdx, rIdx) = simCur.P_joule_mean;
                pElecThmVc(vIdx) = simCur.P_elec;
            end
        end
    end
end
fprintf("\n");

%% 4. Experiment C — Constrained Multi-Objective Design Optimization (fmincon)
propDiamIn = [8, 10, 12];
propRadiiM = (propDiamIn*0.0254)/2;
propAreas = 4*pi*(propRadiiM.^2);

% Battery configurations with realistic pack mass deltas relative to baseline 3S 2.2 Ah
packs = struct( ...
    "name",       {"3S 2.2 Ah", "4S 2.2 Ah", "4S 3.3 Ah"}, ...
    "n_cells",    {3,           4,           4}, ...
    "Q_Ah",       {2.2,         2.2,         3.3}, ...
    "dm_batt",    {0.000,       0.062,       0.165}, ...
    "R_int_cell", {0.035,       0.035,       0.025});

dmGrid = linspace(0.0, 0.60, 49);
nProps = numel(propDiamIn);
nPacks = numel(packs);

endurGrid = zeros(nProps, nPacks, numel(dmGrid));
twrGrid = zeros(nProps, nPacks, numel(dmGrid));
gustGrid = zeros(nProps, nPacks, numel(dmGrid));

optDm = nan(nProps, nPacks);
optEndur = nan(nProps, nPacks);
optTwr = nan(nProps, nPacks);
optGust = nan(nProps, nPacks);
optBinding = strings(nProps, nPacks);

fminOpts = optimoptions("fmincon", ...
    Algorithm="sqp", ...
    Display="off", ...
    FiniteDifferenceStepSize=1e-4, ...
    OptimalityTolerance=1e-6, ...
    ConstraintTolerance=1e-5);

fprintf("============================================================================================\n");
fprintf("EXPERIMENT C: CONSTRAINED fmincon DESIGN OPTIMIZATION (t >= 12 min, TWR >= 1.50, V >= 3.4 V)\n");
fprintf("============================================================================================\n");
fprintf("%-8s  %-10s  %8s  %8s  %8s  %7s  %10s  %-14s\n", ...
    "Prop", "Battery", "dm_batt", "dm_max*", "m_tot*", "TWR*", "t_dyn*", "Binding Limit");
fprintf("%s\n", repmat('-', 1, 88));

for iP = 1:nProps
    areaCur = propAreas(iP);
    for iB = 1:nPacks
        pk = packs(iB);

        % Sweep payload grid for plotting (enforce 3.40 V/cell safe cutoff floor)
        for iM = 1:numel(dmGrid)
            mTot = pStd.m + pk.dm_batt + dmGrid(iM);
            simG = drone.simulate_lipo_discharge(mTot*pStd.g, pStd, ...
                v_c=0, n_cells=pk.n_cells, Q_Ah=pk.Q_Ah, ...
                R_int_cell=pk.R_int_cell, V_cutoff_cell=3.40, A_total=areaCur);
            endurGrid(iP, iB, iM) = simG.t_end_min;
            twrGrid(iP, iB, iM) = pStd.T_max/(mTot*pStd.g);
            gustGrid(iP, iB, iM) = 1.0/mTot;
        end

        % Solve max delta_m via fmincon subject to t_dyn >= 12 min, TWR >= 1.50, V_term >= 3.40 V
        simZero = drone.simulate_lipo_discharge((pStd.m + pk.dm_batt)*pStd.g, pStd, ...
            v_c=0, n_cells=pk.n_cells, Q_Ah=pk.Q_Ah, ...
            R_int_cell=pk.R_int_cell, V_cutoff_cell=3.40, A_total=areaCur);
        twrZero = pStd.T_max/((pStd.m + pk.dm_batt)*pStd.g);

        if simZero.t_end_min >= 12.0 && twrZero >= 1.50
            dmUpper = max(0.0, pStd.T_max/(1.50*pStd.g) - (pStd.m + pk.dm_batt));
            dmInit = 0.5*dmUpper;
            [dmStar, ~, exitFlag] = fmincon(@(dm) -dm, dmInit, [], [], [], [], ...
                0.0, 0.60, @(dm) designConstraints(dm, pStd, pk, areaCur), fminOpts);

            if exitFlag > 0
                mStar = pStd.m + pk.dm_batt + dmStar;
                simStar = drone.simulate_lipo_discharge(mStar*pStd.g, pStd, ...
                    v_c=0, n_cells=pk.n_cells, Q_Ah=pk.Q_Ah, ...
                    R_int_cell=pk.R_int_cell, V_cutoff_cell=3.40, A_total=areaCur);
                twrStar = pStd.T_max/(mStar*pStd.g);

                optDm(iP, iB) = dmStar;
                optEndur(iP, iB) = simStar.t_end_min;
                optTwr(iP, iB) = twrStar;
                optGust(iP, iB) = 1.0/mStar;

                if abs(twrStar - 1.50) < 1e-2 && abs(simStar.t_end_min - 12.0) < 0.08
                    optBinding(iP, iB) = "TWR & Endur.";
                elseif abs(twrStar - 1.50) < 1e-2
                    optBinding(iP, iB) = "TWR >= 1.50";
                else
                    optBinding(iP, iB) = "t >= 12.0 min";
                end

                fprintf("%-8s  %-10s  %7.3f  %7.3f  %7.3f  %7.3f  %8.2f m  %-14s\n", ...
                    sprintf("%d in", propDiamIn(iP)), pk.name, pk.dm_batt, ...
                    dmStar, mStar, twrStar, simStar.t_end_min, optBinding(iP, iB));
            else
                optBinding(iP, iB) = "Infeasible";
                fprintf("%-8s  %-10s  %7.3f      N/A      N/A      N/A        N/A  %-14s\n", ...
                    sprintf("%d in", propDiamIn(iP)), pk.name, pk.dm_batt, "Infeasible");
            end
        else
            optBinding(iP, iB) = "Infeasible";
            fprintf("%-8s  %-10s  %7.3f      N/A      N/A      N/A        N/A  %-14s\n", ...
                sprintf("%d in", propDiamIn(iP)), pk.name, pk.dm_batt, "Infeasible (<12m)");
        end
    end
end
fprintf("\n");

%% 5. Figure 4: Rotor System Identification & Residual Diagnostics
fig4 = figure(Name="Module 02 - Fig 4: Rotor SysID Diagnostics", ...
    Color="w", Units="inches", Position=[0.6, 0.8, 12.6, 5.0]);
tl4 = tiledlayout(fig4, 1, 2, TileSpacing="compact", Padding="compact");

% Left panel: Square-law fit + 95% CI + out-of-sample validation points
ax41 = nexttile(tl4, 1);
hold(ax41, "on");
grid(ax41, "on");
ax41.GridAlpha = 0.25;

rpmFine = linspace(800, 4200, 250)';
w2Fine = (rpmFine*(2*pi/60)).^2;
[tPredOLS, tCiOLS] = predict(mdlOLS, w2Fine, Alpha=0.05);
tPredWLS = kf_wls*w2Fine;

% 95% confidence band
fill(ax41, [rpmFine; flipud(rpmFine)], [tCiOLS(:, 1); flipud(tCiOLS(:, 2))], ...
    oiSky, FaceAlpha=0.25, EdgeColor="none", DisplayName="95\% OLS CI Band");
plot(ax41, rpmFine, tPredOLS, "-", Color=oiBlue, LineWidth=2.2, ...
    DisplayName=sprintf("OLS: $k_f = %.3f\\times 10^{-5}$", kf_ols*1e5));
plot(ax41, rpmFine, tPredWLS, "--", Color=oiGreen, LineWidth=1.9, ...
    DisplayName=sprintf("WLS ($1/\\omega^4$): $k_f = %.3f\\times 10^{-5}$", kf_wls*1e5));

plot(ax41, rpmData(trainIdx), TData(trainIdx), "o", MarkerSize=8, ...
    MarkerFaceColor=oiBlue, MarkerEdgeColor="w", LineWidth=1.3, ...
    DisplayName="Calibration Data (1000--3000 rpm)");
plot(ax41, rpmData(valIdx), TData(valIdx), "d", MarkerSize=9, ...
    MarkerFaceColor=oiVermillion, MarkerEdgeColor=oiBlack, LineWidth=1.2, ...
    DisplayName="Held-Out Validation (3500--4000 rpm)");

text(ax41, 0.97, 0.06, [ ...
    sprintf("OOS RMSE (OLS): $%.1f\\;\\mathrm{mN}$", 1e3*rmse_oos_ols), ...
    sprintf("OOS RMSE (WLS): $%.1f\\;\\mathrm{mN}$", 1e3*rmse_oos_wls), ...
    sprintf("Intercept $p(k_0=0) = %.3f$", pVal_k0)], ...
    Units="normalized", Interpreter="latex", FontSize=8.8, Color=oiBlack, ...
    HorizontalAlignment="right", VerticalAlignment="bottom", ...
    BackgroundColor="w", EdgeColor=oiGrey, LineWidth=0.6, Margin=3);

xlabel(ax41, "Rotor Speed [rpm]", Interpreter="latex", FontSize=11);
ylabel(ax41, "Single-Rotor Thrust $T_{\mathrm{rotor}}\;[\mathrm{N}]$", ...
    Interpreter="latex", FontSize=11);
title(ax41, "(a) Thrust-Stand Square-Law SysID \& Validation Split", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax41, [800, 4200]);
ylim(ax41, [0, 3.65]);
legend(ax41, Location="northwest", Interpreter="latex", FontSize=8.4, Box="on");
set(ax41, TickLabelInterpreter="latex", FontSize=10, Box="on");

% Right panel: Residuals + inset parameter 95% CI comparison
ax42 = nexttile(tl4, 2);
hold(ax42, "on");
grid(ax42, "on");
ax42.GridAlpha = 0.25;

yline(ax42, 0, "-", Color=oiBlack, LineWidth=1.0, HandleVisibility="off");
stem(ax42, rpmData - 45, 1e3*res_ols, Color=oiBlue, LineWidth=1.8, Marker="o", ...
    MarkerFaceColor=oiBlue, MarkerSize=6.5, DisplayName="OLS Residual $T - \hat{T}_{\mathrm{OLS}}$");
stem(ax42, rpmData + 45, 1e3*res_wls, Color=oiVermillion, LineWidth=1.8, Marker="s", ...
    MarkerFaceColor=oiVermillion, MarkerSize=6.5, DisplayName="WLS Residual $T - \hat{T}_{\mathrm{WLS}}$");

xlabel(ax42, "Rotor Speed [rpm]", Interpreter="latex", FontSize=11);
ylabel(ax42, "Residual $T_{\mathrm{meas}} - \hat{T}\;[\mathrm{mN}]$", ...
    Interpreter="latex", FontSize=11);
title(ax42, "(b) OLS vs. WLS Residual Diagnostics \& $k_f$ Confidence Intervals", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax42, [750, 4250]);
ylim(ax42, [-42, 78]);
legend(ax42, Location="northwest", Interpreter="latex", FontSize=8.5, Box="on");
set(ax42, TickLabelInterpreter="latex", FontSize=10, Box="on");

% Inset: 95% CI comparison shifted right/down for extra breathing room
ax4Inset = axes(fig4, Position=[0.722, 0.525, 0.248, 0.310]);
hold(ax4Inset, "on");
grid(ax4Inset, "on");
ax4Inset.GridAlpha = 0.25;

estVals = [kf_ols, kf_wls, kf_free, kf_loo_ols]*1e5;
estLo = [ci_ols(1, 1), ci_wls(1, 1), ci_free(2, 1), ci_loo_ols(1, 1)]*1e5;
estHi = [ci_ols(1, 2), ci_wls(1, 2), ci_free(2, 2), ci_loo_ols(1, 2)]*1e5;
yPos = 1:4;
estCols = {oiBlue, oiGreen, oiPurple, oiOrange};

xline(ax4Inset, pStd.kf*1e5, ":", Color=oiBlack, LineWidth=1.2);
for j = 1:4
    errorbar(ax4Inset, estVals(j), yPos(j), [], [], estVals(j) - estLo(j), ...
        estHi(j) - estVals(j), "o", Color=estCols{j}, MarkerFaceColor=estCols{j}, ...
        MarkerSize=5.5, LineWidth=1.5, CapSize=5);
end
yticks(ax4Inset, 1:4);
yticklabels(ax4Inset, {"OLS", "WLS", "Free $k_0$", "LOO"});
xlabel(ax4Inset, "$k_f \times 10^5\;[\mathrm{N\cdot s^2/rad^2}]$", ...
    Interpreter="latex", FontSize=8.2);
title(ax4Inset, "95\% CI Comparison (Ref. $1.80$)", Interpreter="latex", FontSize=8.5);
xlim(ax4Inset, [1.68, 1.94]);
ylim(ax4Inset, [0.4, 4.6]);
set(ax4Inset, TickLabelInterpreter="latex", FontSize=7.8, Box="on", Color="w");

exportFigurePair(fig4, figDir, "fig04_rotor_sysid_diagnostics");

%% 6. Figure 5: Dynamic LiPo Voltage-Sag Discharge & Climb Power Breakdown
fig5 = figure(Name="Module 02 - Fig 5: Dynamic LiPo Discharge & Climb Loss", ...
    Color="w", Units="inches", Position=[0.9, 1.1, 12.6, 5.0]);
tl5 = tiledlayout(fig5, 1, 2, TileSpacing="compact", Padding="compact");

% Left panel: Terminal Voltage V_term(t) & SoC(t) comparing Standard vs Thermal
ax51 = nexttile(tl5, 1);
yyaxis(ax51, "left");
hold(ax51, "on");
grid(ax51, "on");
ax51.GridAlpha = 0.25;

rCols = {oiBlue, oiOrange, oiVermillion};
pHandles = gobjects(1, 6);
rStr = ["0.02", "0.05", "0.10"];

for rIdx = 1:3
    sS = simHoverStd{rIdx};
    sT = simHoverThm{rIdx};
    pHandles(rIdx) = plot(ax51, sS.t_min, sS.V_term_cell, "-", ...
        Color=rCols{rIdx}, LineWidth=2.1, ...
        DisplayName=sprintf("Std $R=%s\\;\\Omega$ (%.1f m)", rStr(rIdx), sS.t_end_min));
    pHandles(rIdx + 3) = plot(ax51, sT.t_min, sT.V_term_cell, "--", ...
        Color=rCols{rIdx}, LineWidth=1.9, ...
        DisplayName=sprintf("Thm $R=%s\\;\\Omega$ (%.1f m)", rStr(rIdx), sT.t_end_min));
    % Terminal stop markers
    plot(ax51, sS.t_end_min, sS.V_term_end_cell, "o", MarkerSize=6, ...
        MarkerFaceColor=rCols{rIdx}, MarkerEdgeColor="w", HandleVisibility="off");
    plot(ax51, sT.t_end_min, sT.V_term_end_cell, "s", MarkerSize=6, ...
        MarkerFaceColor=rCols{rIdx}, MarkerEdgeColor=oiBlack, HandleVisibility="off");
end

yline(ax51, 3.30, ":", Color=oiBlack, LineWidth=1.4, HandleVisibility="off");
xline(ax51, pwrStd0.t_static_min, ":", Color=oiBlue, LineWidth=1.2, HandleVisibility="off");
xline(ax51, pwrThm0.t_static_min, ":", Color=oiGrey, LineWidth=1.2, HandleVisibility="off");

text(ax51, 0.4, 3.255, "Cutoff $3.30\;\mathrm{V/cell}$", Interpreter="latex", ...
    FontSize=8.5, Color=oiBlack);
text(ax51, pwrStd0.t_static_min - 0.25, 4.17, ["Std static", sprintf("%.1f min", pwrStd0.t_static_min)], ...
    Interpreter="latex", FontSize=8.0, Color=oiBlue, HorizontalAlignment="right", VerticalAlignment="top");
text(ax51, pwrThm0.t_static_min - 0.25, 4.17, ["Thm static", sprintf("%.1f min", pwrThm0.t_static_min)], ...
    Interpreter="latex", FontSize=8.0, Color=oiGrey, HorizontalAlignment="right", VerticalAlignment="top");

ylabel(ax51, "Terminal Voltage $V_{\mathrm{term}}\;[\mathrm{V/cell}]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax51, [3.20, 4.24]);
ax51.YColor = oiBlack;

yyaxis(ax51, "right");
plot(ax51, simHoverStd{1}.t_min, 100*simHoverStd{1}.SoC, "-.", Color=oiGreen, ...
    LineWidth=1.5, HandleVisibility="off");
plot(ax51, simHoverStd{3}.t_min, 100*simHoverStd{3}.SoC, ":", Color=oiGreen, ...
    LineWidth=1.5, HandleVisibility="off");
yline(ax51, 20, "--", Color=oiGreen, LineWidth=1.0, HandleVisibility="off");
text(ax51, 18.8, 23.5, "20\% SoC", Interpreter="latex", FontSize=8.2, ...
    Color=oiGreen, HorizontalAlignment="right");
ylabel(ax51, "State of Charge $\mathrm{SoC}\;[\%]$ (green curves)", ...
    Interpreter="latex", FontSize=10.0);
ylim(ax51, [0, 108]);
ax51.YColor = oiGreen;

yyaxis(ax51, "left");
xlabel(ax51, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=11);
title(ax51, "(a) Dynamic ODE45 Voltage-Sag Cutoffs vs. Static Limits", ...
    Interpreter="latex", FontSize=11.3);
xlim(ax51, [0, 19.6]);
lgd51 = legend(ax51, pHandles, Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=7.8, Box="on");
lgd51.Location = "southoutside";
set(ax51, TickLabelInterpreter="latex", FontSize=9.8, Box="on");

% Right panel: Glauert climb power multiplier + I^2*R_int breakdown vs v_c
ax52 = nexttile(tl5, 2);
vcFine = linspace(0, 3.0, 200);
multStd = zeros(size(vcFine));
multThm = zeros(size(vcFine));
for i = 1:numel(vcFine)
    pS = drone.momentum_power(pStd.W, pStd, v_c=vcFine(i));
    pT = drone.momentum_power(pThm.W, pThm, v_c=vcFine(i));
    multStd(i) = pS.climb_multiplier;
    multThm(i) = pT.climb_multiplier;
end

yyaxis(ax52, "left");
hold(ax52, "on");
grid(ax52, "on");
ax52.GridAlpha = 0.25;

% Bar breakdown of Joule loss I^2*R_pack at v_c = 0, 1, 2 m/s (R_int = 0.05 ohm/cell)
barX = [0.0, 1.0, 2.0];
barMat = [jouleStdVc(:, 2), jouleThmVc(:, 2)]; % R_int = 0.05 ohm/cell
b5 = bar(ax52, barX, barMat, 0.48, EdgeColor=oiBlack, LineWidth=0.9);
b5(1).FaceColor = oiSky;
b5(1).DisplayName = "Std $I^2R_{\mathrm{pack}}$ ($0.05\;\Omega$)";
b5(2).FaceColor = oiOrange;
b5(2).DisplayName = "Thm $I^2R_{\mathrm{pack}}$ ($0.05\;\Omega$)";

for i = 1:numel(barX)
    if i == 3
        % Offset 9.0W label cleanly above the Glauert curve with a subtle tick
        plot(ax52, [barX(i) - 0.15, barX(i) - 0.15], [barMat(i, 1) + 0.15, 11.45], ...
            "-", Color=oiBlue, LineWidth=0.8, HandleVisibility="off");
        text(ax52, barX(i) - 0.15, 12.15, sprintf("%.1fW", barMat(i, 1)), ...
            Interpreter="latex", FontSize=8.0, Color=oiBlue, HorizontalAlignment="center", ...
            BackgroundColor="w", EdgeColor=oiBlue, LineWidth=0.45, Margin=1.2);
    else
        text(ax52, barX(i) - 0.15, barMat(i, 1) + 0.65, sprintf("%.1fW", barMat(i, 1)), ...
            Interpreter="latex", FontSize=8.0, Color=oiBlue, HorizontalAlignment="center", ...
            BackgroundColor=[1, 1, 1, 0.75], Margin=1);
    end
    text(ax52, barX(i) + 0.15, barMat(i, 2) + 0.65, sprintf("%.1fW", barMat(i, 2)), ...
        Interpreter="latex", FontSize=8.0, Color=oiVermillion, HorizontalAlignment="center", ...
        BackgroundColor=[1, 1, 1, 0.75], Margin=1);
end

ylabel(ax52, "Mean Joule Heat Loss $I^2 R_{\mathrm{pack}}\;[\mathrm{W}]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax52, [0, 22]);
ax52.YColor = oiBlack;

yyaxis(ax52, "right");
pMultS = plot(ax52, vcFine, multStd, "-", Color=oiBlue, LineWidth=2.3, ...
    DisplayName="Std Glauert $P(v_c)/P(0)$");
pMultT = plot(ax52, vcFine, multThm, "--", Color=oiVermillion, LineWidth=2.1, ...
    DisplayName="Thm Glauert $P(v_c)/P(0)$");
plot(ax52, 2.0, pwrStd2.climb_multiplier, "o", MarkerSize=7, ...
    MarkerFaceColor=oiBlue, MarkerEdgeColor="w", HandleVisibility="off");
text(ax52, 1.85, pwrStd2.climb_multiplier + 0.16, ...
    sprintf("$1.29\\times$ ($P_{\\mathrm{ideal}}=%.1f\\;\\mathrm{W}$)", pwrStd2.P_ideal), ...
    Interpreter="latex", FontSize=8.3, Color=oiBlue, HorizontalAlignment="right", ...
    BackgroundColor="w", EdgeColor=oiBlue, LineWidth=0.5, Margin=2);

ylabel(ax52, "Glauert Climb Power Multiplier $P(v_c)/P(0)\;[-]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax52, [0.95, 1.68]);
ax52.YColor = oiBlue;
ax52.TickDir = "out";

yyaxis(ax52, "left");
ax52.TickDir = "out";
xlabel(ax52, "Axial Climb Rate $v_c\;[\mathrm{m/s}]$", Interpreter="latex", FontSize=11);
title(ax52, "(b) Glauert Climb Penalty \& $I^2R_{\mathrm{int}}$ Heating Breakdown", ...
    Interpreter="latex", FontSize=11.3);
xlim(ax52, [-0.45, 3.05]);
lgd52 = legend(ax52, [b5(1), b5(2), pMultS, pMultT], ...
    Orientation="horizontal", NumColumns=2, Interpreter="latex", FontSize=7.8, Box="on");
lgd52.Location = "southoutside";
set(ax52, TickLabelInterpreter="latex", FontSize=9.8, Box="on");

exportFigurePair(fig5, figDir, "fig05_dynamic_lipo_discharge");

%% 7. Figure 6: Constrained Design-Space & Endurance vs. Gust-Resistance Pareto
fig6 = figure(Name="Module 02 - Fig 6: Design Pareto Frontier", ...
    Color="w", Units="inches", Position=[1.2, 1.4, 12.6, 5.1]);
tl6 = tiledlayout(fig6, 1, 2, TileSpacing="compact", Padding="compact");

% Left panel: Dynamic Endurance vs Payload across prop diameters & packs + fmincon optima
ax61 = nexttile(tl6, 1);
hold(ax61, "on");
grid(ax61, "on");
ax61.GridAlpha = 0.25;

% Shaded infeasible zone below 12-min mission floor
patch([0, 0.60, 0.60, 0], [0, 0, 12.0, 12.0], [0.985, 0.92, 0.90], ...
    Parent=ax61, EdgeColor="none", FaceAlpha=0.55, HandleVisibility="off");
yline(ax61, 12.0, "--", Color=oiVermillion, LineWidth=1.5, HandleVisibility="off");
text(ax61, 0.365, 10.65, "Mission floor ($12.0\;\mathrm{min}$)", Interpreter="latex", ...
    FontSize=8.4, Color=oiVermillion, HorizontalAlignment="right", ...
    BackgroundColor=[1, 1, 1, 0.72], Margin=1.5);

% Plot representative pack x prop combinations (line style = prop size, color = pack)
packCols = {oiBlue, oiGreen, oiOrange};
propStyles = {":", "-", "--"};
curveHandles = gobjects(1, 6);

% 10-inch baseline across all 3 battery packs
for iB = 1:nPacks
    curveHandles(iB) = plot(ax61, dmGrid, squeeze(endurGrid(2, iB, :)), ...
        LineStyle=propStyles{2}, Color=packCols{iB}, LineWidth=2.2, ...
        DisplayName=sprintf("$10^{\\prime\\prime}$ + %s", packs(iB).name));
end
% 8-inch baseline + 12-inch max-payload (4S 2.2 Ah) & max-endurance (4S 3.3 Ah)
curveHandles(4) = plot(ax61, dmGrid, squeeze(endurGrid(1, 1, :)), ...
    LineStyle=propStyles{1}, Color=oiPurple, LineWidth=1.9, ...
    DisplayName="$8^{\prime\prime}$ + 3S 2.2 Ah");
curveHandles(5) = plot(ax61, dmGrid, squeeze(endurGrid(3, 2, :)), ...
    LineStyle="-.", Color=oiSky, LineWidth=2.1, ...
    DisplayName="$12^{\prime\prime}$ + 4S 2.2 Ah (max $\Delta m$)");
curveHandles(6) = plot(ax61, dmGrid, squeeze(endurGrid(3, 3, :)), ...
    LineStyle=propStyles{3}, Color=oiBlack, LineWidth=2.0, ...
    DisplayName="$12^{\prime\prime}$ + 4S 3.3 Ah");

% Mark all feasible fmincon optima for displayed curves
hOptMarker = plot(ax61, NaN, NaN, "p", MarkerSize=11, MarkerFaceColor=oiVermillion, ...
    MarkerEdgeColor=oiBlack, LineWidth=1.0, DisplayName="\texttt{fmincon}\ Optimum");
for iP = 1:nProps
    for iB = 1:nPacks
        if ~isnan(optDm(iP, iB))
            if (iP == 2) || (iP == 1 && iB == 1) || (iP == 3 && iB >= 2)
                plot(ax61, optDm(iP, iB), optEndur(iP, iB), "p", MarkerSize=11, ...
                    MarkerFaceColor=oiVermillion, MarkerEdgeColor=oiBlack, ...
                    LineWidth=1.0, HandleVisibility="off");
            end
        end
    end
end

xlabel(ax61, "Extra Payload Mass $\Delta m\;[\mathrm{kg}]$", Interpreter="latex", FontSize=11);
ylabel(ax61, "Dynamic Endurance ($V_{\mathrm{term}} \ge 3.4\;\mathrm{V}$) [min]", ...
    Interpreter="latex", FontSize=10.5);
title(ax61, "(a) Dynamic Endurance vs. Payload \& \texttt{fmincon}\ Optima", ...
    Interpreter="latex", FontSize=11.3);
xlim(ax61, [0, 0.50]);
ylim(ax61, [4, 34]);
lgd61 = legend(ax61, [curveHandles, hOptMarker], Orientation="horizontal", ...
    NumColumns=2, Interpreter="latex", FontSize=8.0, Box="on");
lgd61.Location = "southoutside";
set(ax61, TickLabelInterpreter="latex", FontSize=9.8, Box="on");

% Right panel: Multi-Objective Pareto Frontier linking Module 1 Fig 3b (1/m) to Module 2
ax62 = nexttile(tl6, 2);
hold(ax62, "on");
grid(ax62, "on");
ax62.GridAlpha = 0.25;

% Infeasible regions: TWR < 1.50 (1/m < 1.00 kg^-1) and Endurance < 12 min
patch([0.65, 1.00, 1.00, 0.65], [4, 4, 34, 34], [0.985, 0.92, 0.90], ...
    Parent=ax62, EdgeColor="none", FaceAlpha=0.55, HandleVisibility="off");
patch([1.00, 1.40, 1.40, 1.00], [4, 4, 12.0, 12.0], [0.985, 0.95, 0.88], ...
    Parent=ax62, EdgeColor="none", FaceAlpha=0.55, HandleVisibility="off");
xline(ax62, 1.00, "--", Color=oiVermillion, LineWidth=1.5, HandleVisibility="off");
yline(ax62, 12.0, "--", Color=oiOrange, LineWidth=1.4, HandleVisibility="off");

% Collect all feasible design points across all 9 (prop x pack) combinations
nGridPts = numel(dmGrid);
allGustBuf = zeros(nProps*nPacks*nGridPts, 1);
allEndurBuf = zeros(nProps*nPacks*nGridPts, 1);
nFeasTot = 0;
propMarker = {"^", "o", "s"};
p6Handles = gobjects(1, 3);

for iP = 1:nProps
    gProp = reshape(gustGrid(iP, :, :), [], 1);
    eProp = reshape(endurGrid(iP, :, :), [], 1);
    tProp = reshape(twrGrid(iP, :, :), [], 1);
    feas = (tProp >= 1.50) & (eProp >= 12.0);
    nAdd = nnz(feas);
    if nAdd > 0
        allGustBuf((nFeasTot + 1):(nFeasTot + nAdd)) = gProp(feas);
        allEndurBuf((nFeasTot + 1):(nFeasTot + nAdd)) = eProp(feas);
        nFeasTot = nFeasTot + nAdd;
    end
    p6Handles(iP) = scatter(ax62, gProp, eProp, 22, packCols{iP}, propMarker{iP}, ...
        "filled", MarkerFaceAlpha=0.45, ...
        DisplayName=sprintf("$%d^{\\prime\\prime}$ Prop Designs", propDiamIn(iP)));
end

allGust = allGustBuf(1:nFeasTot);
allEndur = allEndurBuf(1:nFeasTot);

% Extract exact non-dominated Pareto front: minimize gust sensitivity (1/m) & maximize endurance
[gSorted, ord] = sort(allGust, "ascend");
eSorted = allEndur(ord);
paretoMask = false(size(gSorted));
bestE = -Inf;
for i = 1:numel(gSorted)
    if eSorted(i) > bestE + 1e-6
        paretoMask(i) = true;
        bestE = eSorted(i);
    end
end
paretoG = gSorted(paretoMask);
paretoE = eSorted(paretoMask);

pPareto = plot(ax62, paretoG, paretoE, "-", Color=oiBlack, LineWidth=2.6, ...
    DisplayName="Pareto Frontier (Min $1/m$, Max $t$)");
plot(ax62, paretoG, paretoE, "o", MarkerSize=5.5, MarkerFaceColor=oiVermillion, ...
    MarkerEdgeColor=oiBlack, HandleVisibility="off");

% Reference links back to Lesson 1 Fig. 3b (Standard 0.75 kg & Thermal 0.90 kg)
xline(ax62, 1/pStd.m, ":", Color=oiBlue, LineWidth=1.1, HandleVisibility="off");
xline(ax62, 1/pThm.m, ":", Color=oiOrange, LineWidth=1.1, HandleVisibility="off");
text(ax62, 1/pStd.m - 0.01, 32.5, "Std $0.75\;\mathrm{kg}$", Interpreter="latex", ...
    FontSize=8.0, Color=oiBlue, HorizontalAlignment="right");
text(ax62, 1/pThm.m + 0.01, 32.5, "Thm $0.90\;\mathrm{kg}$", Interpreter="latex", ...
    FontSize=8.0, Color=oiOrange, HorizontalAlignment="left");
text(ax62, 0.82, 26.0, ["Infeasible", "$\mathrm{TWR} < 1.50$"], ...
    Interpreter="latex", FontSize=8.5, Color=oiVermillion, HorizontalAlignment="center", ...
    BackgroundColor="w", EdgeColor=oiVermillion, LineWidth=0.5, Margin=2);

xlabel(ax62, "Gust Sensitivity $1/m\;[\mathrm{m/s^2\;per\;N}]$ (Lower = More Gust-Resistant)", ...
    Interpreter="latex", FontSize=10.2);
ylabel(ax62, "Dynamic Endurance $t_{\mathrm{dyn}}\;[\mathrm{min}]$", ...
    Interpreter="latex", FontSize=10.5);
title(ax62, "(b) Pareto Trade-Off: Endurance vs. Gust Resistance (Module 1 $\leftrightarrow$ 2)", ...
    Interpreter="latex", FontSize=11.0);
xlim(ax62, [0.68, 1.38]);
ylim(ax62, [4, 34]);
lgd62 = legend(ax62, [p6Handles, pPareto], Orientation="horizontal", ...
    NumColumns=2, Interpreter="latex", FontSize=8.0, Box="on");
lgd62.Location = "southoutside";
set(ax62, TickLabelInterpreter="latex", FontSize=9.8, Box="on");

exportFigurePair(fig6, figDir, "fig06_design_pareto_frontier");

% Bring all 3 Module 02 figures cleanly to foreground
figure(fig4);
figure(fig5);
figure(fig6);
drawnow;

fprintf("Saved 3 Module 02 figures (600 DPI PNG + vector PDF) to:\n  %s\n", figDir);

%% Local Helper Functions
function [c, ceq] = designConstraints(dm, pStd, pk, areaCur)
%DESIGNCONSTRAINTS Nonlinear constraints for fmincon payload maximization.
%   Enforces:
%     1) Dynamic endurance >= 12.0 min (with V_term >= 3.40 V/cell cutoff)
%     2) TWR >= 1.50
%     3) End-of-flight terminal voltage >= 3.40 V/cell
mTot = pStd.m + pk.dm_batt + dm;
twrVal = pStd.T_max/(mTot*pStd.g);
simVal = drone.simulate_lipo_discharge(mTot*pStd.g, pStd, ...
    v_c=0, n_cells=pk.n_cells, Q_Ah=pk.Q_Ah, ...
    R_int_cell=pk.R_int_cell, V_cutoff_cell=3.40, A_total=areaCur);

c = [ ...
    12.0 - simVal.t_end_min; ...
    1.50 - twrVal; ...
    3.40 - simVal.V_term_end_cell - 1e-4];
ceq = [];
end

function exportFigurePair(figHandle, outputDir, baseName)
%EXPORTFIGUREPAIR Export figure as 600 DPI PNG and vector PDF.
pngFile = fullfile(outputDir, baseName + ".png");
pdfFile = fullfile(outputDir, baseName + ".pdf");
exportgraphics(figHandle, pngFile, Resolution=600);
exportgraphics(figHandle, pdfFile, ContentType="vector");
end
