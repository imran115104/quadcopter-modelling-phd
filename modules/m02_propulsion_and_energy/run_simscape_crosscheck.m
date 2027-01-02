%% Module 02: Simscape Battery Cross-Validation (Stage A Parity & Stage B Thermal/1-RC)
% Cross-validates +drone/simulate_lipo_discharge.m (ODE45) against the
% Simscape Battery companion model (quad_lipo_companion.slx):
%   Stage A: Isothermal pure-R0 parity check on Standard (0.75 kg) & Thermal
%            (0.90 kg) hover, reporting |Delta t_end|, V_term(0), V_term(end),
%            RMS(V_ode45 - V_simscape) [mV], and RMS(SoC diff) [%].
%   Stage B: 1-RC polarization (R1, tau1) + lumped convective thermal mass
%            on the Thermal (0.90 kg) pulsed-climb mission (three 20 s climbs
%            at 2 m/s spaced 3 min apart), quantifying 1-RC sag/rebound and
%            total pack temperature rise Delta T_pack [deg C].
%   Exports:
%     - figures/fig07a_simscape_block_diagram.png (300 DPI Simulink canvas)
%     - figures/fig07_ode45_vs_simscape_battery.{png,pdf} (600 DPI PNG + vector PDF)

%% 1. Environment, Paths & Palette
scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end
if ~contains(path, scriptDir)
    addpath(scriptDir);
end

figDir = fullfile(scriptDir, "figures");
if ~exist(figDir, "dir")
    mkdir(figDir);
end

oiBlue = [0.000, 0.447, 0.698];       % #0072B2
oiVermillion = [0.835, 0.369, 0.000]; % #D55E00
oiGreen = [0.000, 0.620, 0.451];      % #009E73
oiOrange = [0.902, 0.624, 0.000];     % #E69F00
oiPurple = [0.800, 0.475, 0.655];     % #CC79A7
oiBlack = [0.102, 0.102, 0.102];
oiGrey = [0.550, 0.550, 0.550];

mdlName = "quad_lipo_companion";
mdlPath = fullfile(scriptDir, mdlName + ".slx");
if ~exist(mdlPath, "file")
    build_lipo_simscape_model();
end
if ~bdIsLoaded(mdlName)
    load_system(mdlPath);
end

pStd = drone.params("standard");
pThm = drone.params("thermal");
bp = drone.lipo_pack_params();

%% 2. Export Clean Simscape Block Diagram Image (fig07a)
diagPng = fullfile(figDir, "fig07a_simscape_block_diagram.png");
open_system(mdlName);
print("-s" + mdlName, "-dpng", "-r300", diagPng);
fprintf("Exported Simscape block diagram:\n  %s\n\n", diagPng);

%% 3. Stage A — ODE45 vs. Simscape Isothermal Pure-R0 Parity Check
odeStd = drone.simulate_lipo_discharge(pStd.W, pStd, v_c=0);
odeThm = drone.simulate_lipo_discharge(pThm.W, pThm, v_c=0);

simStdA = runSimscapeMission(mdlName, "hover_std", "stageA", pStd, bp);
simThmA = runSimscapeMission(mdlName, "hover_thermal", "stageA", pThm, bp);

parStd = computeParityMetrics(odeStd, simStdA);
parThm = computeParityMetrics(odeThm, simThmA);

fprintf("====================================================================================================\n");
fprintf("STAGE A PARITY CHECK: ODE45 (+drone/simulate_lipo_discharge) VS. SIMSCAPE BATTERY (Isothermal R0)\n");
fprintf("====================================================================================================\n");
fprintf("%-18s  %10s  %10s  %9s  %8s  %8s  %9s  %9s  %8s\n", ...
    "Case", "t_ODE[min]", "t_SIM[min]", "|dt|[min]", "V0_O[V]", "V0_S[V]", ...
    "Vend_O[V]", "Vend_S[V]", "RMS_V[mV]");
fprintf("%s\n", repmat('-', 1, 100));
fprintf("%-18s  %10.4f  %10.4f  %9.5f  %8.4f  %8.4f  %9.4f  %9.4f  %8.3f\n", ...
    "Standard (0.75 kg)", odeStd.t_end_min, simStdA.t_end_min, parStd.dt_end_min, ...
    odeStd.V_term(1), simStdA.V_term(1), odeStd.V_term(end), simStdA.V_term(end), parStd.rms_V_mV);
fprintf("%-18s  %10.4f  %10.4f  %9.5f  %8.4f  %8.4f  %9.4f  %9.4f  %8.3f\n", ...
    "Thermal  (0.90 kg)", odeThm.t_end_min, simThmA.t_end_min, parThm.dt_end_min, ...
    odeThm.V_term(1), simThmA.V_term(1), odeThm.V_term(end), simThmA.V_term(end), parThm.rms_V_mV);
fprintf("\nAdditional Stage A Parity Metrics:\n");
fprintf("  Standard (0.75 kg): RMS(SoC_ode45 - SoC_simscape) = %.4f%% | Max |Delta V| = %.3f mV\n", ...
    parStd.rms_SoC_pct, parStd.max_V_mV);
fprintf("  Thermal  (0.90 kg): RMS(SoC_ode45 - SoC_simscape) = %.4f%% | Max |Delta V| = %.3f mV\n\n", ...
    parThm.rms_SoC_pct, parThm.max_V_mV);

%% 4. Stage B — Pulsed-Climb 1-RC Polarization & Thermal Elevation (Thermal 0.90 kg)
simPulseR0 = runSimscapeMission(mdlName, "climb_pulse", "stageA", pThm, bp);
simPulseRC = runSimscapeMission(mdlName, "climb_pulse", "stageB", pThm, bp);

% Quantify sag and post-pulse 1-RC rebound for each of the three 20 s climbs
pulseWindows = [30, 50; 210, 230; 390, 410];
fprintf("====================================================================================================\n");
fprintf("STAGE B PHYSICAL ELEVATION: 1-RC POLARIZATION (R1=%.3f Ohm/cell, tau1=%.0f s) + CONVECTIVE THERMAL\n", ...
    bp.R1_cell, bp.tau1);
fprintf("====================================================================================================\n");
fprintf("Mission: Thermal 0.90 kg, three 20 s climbs at v_c = 2.0 m/s spaced 3 min apart ([30-50], [210-230], [390-410] s)\n");
fprintf("  Pure-R0 Pulsed Endurance: %.3f min | Final SoC = %.2f%% | Final V_term = %.3f V\n", ...
    simPulseR0.t_end_min, 100*simPulseR0.SoC(end), simPulseR0.V_term(end));
fprintf("  Stage B 1-RC Endurance:   %.3f min | Final SoC = %.2f%% | Final V_term = %.3f V\n", ...
    simPulseRC.t_end_min, 100*simPulseRC.SoC(end), simPulseRC.V_term(end));
fprintf("  Thermal Response: T_pack(0) = %.2f deg C -> T_pack(end) = %.2f deg C (Delta T = +%.2f deg C)\n", ...
    simPulseRC.T_pack(1), simPulseRC.T_pack(end), simPulseRC.T_pack(end) - simPulseRC.T_pack(1));
fprintf("  Ohmic Joule Power I^2*R0: hover = %.2f W | peak during 2 m/s climb = %.2f W\n\n", ...
    min(simPulseRC.P_joule_R0(simPulseRC.t_s > 5)), max(simPulseRC.P_joule_R0));

fprintf("%-8s  %12s  %12s  %13s  %14s\n", ...
    "Pulse", "V_min R0 [V]", "V_min 1RC[V]", "Extra Sag[mV]", "Peak Rebd[mV]");
fprintf("%s\n", repmat('-', 1, 68));
for pIdx = 1:size(pulseWindows, 1)
    tStart = pulseWindows(pIdx, 1);
    tEnd = pulseWindows(pIdx, 2);
    if simPulseRC.t_s(end) > tStart + 0.5
        tEffEnd = min(tEnd, simPulseRC.t_s(end));
        mRC = (simPulseRC.t_s >= tStart) & (simPulseRC.t_s <= tEffEnd);
        mR0 = (simPulseR0.t_s >= tStart) & (simPulseR0.t_s <= tEffEnd);
        vMinRC = min(simPulseRC.V_term(mRC));
        vMinR0 = min(simPulseR0.V_term(mR0));
        extraSag_mV = 1e3*(vMinR0 - vMinRC);

        if simPulseRC.t_s(end) > tEnd + 1.0
            mPost = (simPulseRC.t_s >= tEnd + 0.2) & (simPulseRC.t_s <= min(tEnd + 10.0, simPulseRC.t_s(end)));
            peakRebound_mV = 1e3*(max(simPulseRC.V_term(mPost)) - vMinRC);
            fprintf("Pulse %-2d  %12.4f  %12.4f  %13.1f  %14.1f\n", ...
                pIdx, vMinR0, vMinRC, extraSag_mV, peakRebound_mV);
        else
            fprintf("Pulse %-2d  %12.4f  %12.4f  %13.1f  (cutoff at t=%.1f s)\n", ...
                pIdx, vMinR0, vMinRC, extraSag_mV, simPulseRC.t_s(end));
        end
    elseif abs(simPulseRC.t_s(end) - tStart) <= 0.5
        fprintf("Pulse %-2d  (onset at t = %.1f s triggered 9.90 V voltage cutoff)\n", ...
            pIdx, simPulseRC.t_s(end));
    else
        fprintf("Pulse %-2d  (cutoff occurred at t = %.1f s before pulse)\n", ...
            pIdx, simPulseRC.t_s(end));
    end
end
fprintf("\n");

%% 5. Publication Figure 7 (2x2 Okabe-Ito): ODE45 vs. Simscape Cross-Validation
fig7 = figure(Name="Module 02 - Fig 7: ODE45 vs. Simscape Battery Cross-Validation", ...
    Color="w", Units="inches", Position=[0.7, 0.5, 13.0, 8.2]);
tl7 = tiledlayout(fig7, 2, 2, TileSpacing="compact", Padding="compact");
title(tl7, "Module 02 Cross-Validation: Analytical ODE45 vs. Simscape Battery (Table-Based)", ...
    Interpreter="latex", FontSize=13, Color=oiBlack);

% (a) Stage A V_term(t) overlay (Standard & Thermal hover)
ax7a = nexttile(tl7, 1);
hold(ax7a, "on");
grid(ax7a, "on");
ax7a.GridAlpha = 0.25;

plot(ax7a, odeStd.t_min, odeStd.V_term, "-", Color=oiBlue, LineWidth=2.4, ...
    DisplayName="Std 0.75 kg (ODE45)");
plot(ax7a, simStdA.t_min, simStdA.V_term, "--", Color=oiGreen, LineWidth=2.0, ...
    DisplayName="Std 0.75 kg (Simscape)");
plot(ax7a, odeThm.t_min, odeThm.V_term, "-", Color=oiVermillion, LineWidth=2.4, ...
    DisplayName="Thm 0.90 kg (ODE45)");
plot(ax7a, simThmA.t_min, simThmA.V_term, ":", Color=oiOrange, LineWidth=2.3, ...
    DisplayName="Thm 0.90 kg (Simscape)");
yline(ax7a, bp.V_cutoff_pack, ":", Color=oiBlack, LineWidth=1.2, HandleVisibility="off");
text(ax7a, 0.4, bp.V_cutoff_pack - 0.11, "Cutoff $3\times 3.30 = 9.90\;\mathrm{V}$", ...
    Interpreter="latex", FontSize=8.5, Color=oiBlack);

xlabel(ax7a, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=10.5);
ylabel(ax7a, "Pack Terminal Voltage $V_{\mathrm{term}}\;[\mathrm{V}]$", ...
    Interpreter="latex", FontSize=10.5);
title(ax7a, "(a) Stage A Isothermal Parity: $V_{\mathrm{term}}(t)$ Overlay", ...
    Interpreter="latex", FontSize=11.0);
xlim(ax7a, [0, 18.4]);
ylim(ax7a, [9.65, 12.25]);
lgd7a = legend(ax7a, Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=8.2, Box="on");
lgd7a.Location = "northoutside";
set(ax7a, TickLabelInterpreter="latex", FontSize=9.5, Box="on");

% (b) Millivolt discrepancy trace V_ode45 - V_simscape [mV]
ax7b = nexttile(tl7, 2);
hold(ax7b, "on");
grid(ax7b, "on");
ax7b.GridAlpha = 0.25;

patch([0, 18.4, 18.4, 0], [-5, -5, 5, 5], [0.92, 0.97, 0.94], ...
    Parent=ax7b, EdgeColor="none", FaceAlpha=0.60, HandleVisibility="off");
yline(ax7b, 0, "-", Color=oiBlack, LineWidth=0.9, HandleVisibility="off");
yline(ax7b, 5, "--", Color=oiGreen, LineWidth=1.1, HandleVisibility="off");
yline(ax7b, -5, "--", Color=oiGreen, LineWidth=1.1, HandleVisibility="off");

plot(ax7b, parStd.t_grid/60, parStd.v_diff_mV, "-", Color=oiBlue, LineWidth=2.0, ...
    DisplayName=sprintf("Std 0.75 kg (RMS $= %.3f\\;\\mathrm{mV}$)", parStd.rms_V_mV));
plot(ax7b, parThm.t_grid/60, parThm.v_diff_mV, "--", Color=oiVermillion, LineWidth=2.0, ...
    DisplayName=sprintf("Thm 0.90 kg (RMS $= %.3f\\;\\mathrm{mV}$)", parThm.rms_V_mV));

text(ax7b, 17.8, 4.15, "$+5\;\mathrm{mV}$ parity gate", Interpreter="latex", ...
    FontSize=8.4, Color=oiGreen, HorizontalAlignment="right");
text(ax7b, 17.8, -4.35, "$-5\;\mathrm{mV}$ parity gate", Interpreter="latex", ...
    FontSize=8.4, Color=oiGreen, HorizontalAlignment="right");

xlabel(ax7b, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=10.5);
ylabel(ax7b, "$V_{\mathrm{ODE45}} - V_{\mathrm{Simscape}}\;[\mathrm{mV}]$", ...
    Interpreter="latex", FontSize=10.5);
title(ax7b, "(b) Stage A Millivolt Discrepancy Trace", Interpreter="latex", FontSize=11.0);
xlim(ax7b, [0, 18.4]);
ylim(ax7b, [-6.0, 6.0]);
lgd7b = legend(ax7b, Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=8.2, Box="on");
lgd7b.Location = "northoutside";
set(ax7b, TickLabelInterpreter="latex", FontSize=9.5, Box="on");

% (c) Stage B pulsed-climb 1-RC voltage sag & exponential rebound
ax7c = nexttile(tl7, 3);
hold(ax7c, "on");
grid(ax7c, "on");
ax7c.GridAlpha = 0.25;

for pIdx = 1:size(pulseWindows, 1)
    t1m = pulseWindows(pIdx, 1)/60;
    t2m = pulseWindows(pIdx, 2)/60;
    patch([t1m, t2m, t2m, t1m], [9.6, 9.6, 12.2, 12.2], [1.0, 0.94, 0.86], ...
        Parent=ax7c, EdgeColor="none", FaceAlpha=0.65, HandleVisibility="off");
end
plot(ax7c, simPulseR0.t_min, simPulseR0.V_term, "--", Color=oiBlue, LineWidth=1.8, ...
    DisplayName="Pure-$R_0$ Reference");
plot(ax7c, simPulseRC.t_min, simPulseRC.V_term, "-", Color=oiVermillion, LineWidth=2.2, ...
    DisplayName="Stage B: 1-RC ($R_1, \tau_1=25\;\mathrm{s}$)");
yline(ax7c, bp.V_cutoff_pack, ":", Color=oiBlack, LineWidth=1.2, HandleVisibility="off");

xlabel(ax7c, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=10.5);
ylabel(ax7c, "Pack Terminal Voltage $V_{\mathrm{term}}\;[\mathrm{V}]$", ...
    Interpreter="latex", FontSize=10.5);
title(ax7c, "(c) Stage B Pulsed Climb ($2\;\mathrm{m/s}$): 1-RC Sag \& Rebound", ...
    Interpreter="latex", FontSize=11.0);
xlim(ax7c, [0, max(simPulseR0.t_min(end), simPulseRC.t_min(end)) + 0.5]);
ylim(ax7c, [9.75, 12.10]);
lgd7c = legend(ax7c, Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=8.2, Box="on");
lgd7c.Location = "northoutside";
set(ax7c, TickLabelInterpreter="latex", FontSize=9.5, Box="on");

% Zoom inset on Pulse 1 [20, 100] s showing 1-RC polarization sag & exponential rebound
ax7cInset = axes(fig7, Position=[0.245, 0.215, 0.205, 0.145]);
hold(ax7cInset, "on");
grid(ax7cInset, "on");
ax7cInset.GridAlpha = 0.25;
patch([30, 50, 50, 30], [10.0, 10.0, 12.0, 12.0], [1.0, 0.94, 0.86], ...
    Parent=ax7cInset, EdgeColor="none", FaceAlpha=0.70);
plot(ax7cInset, simPulseR0.t_s, simPulseR0.V_term, "--", Color=oiBlue, LineWidth=1.5);
plot(ax7cInset, simPulseRC.t_s, simPulseRC.V_term, "-", Color=oiVermillion, LineWidth=1.8);
xlim(ax7cInset, [20, 100]);
ylim(ax7cInset, [10.45, 11.75]);
xlabel(ax7cInset, "$t\;[\mathrm{s}]$", Interpreter="latex", FontSize=7.8);
ylabel(ax7cInset, "$V\;[\mathrm{V}]$", Interpreter="latex", FontSize=7.8);
title(ax7cInset, "Pulse 1 Zoom ($\tau_1 = 25\;\mathrm{s}$ rebound)", ...
    Interpreter="latex", FontSize=7.8);
set(ax7cInset, TickLabelInterpreter="latex", FontSize=7.4, Box="on", Color="w");

% (d) Stage B Pack Temperature Rise T_pack(t) & Joule Loss I^2*R0
ax7d = nexttile(tl7, 4);
yyaxis(ax7d, "left");
hold(ax7d, "on");
grid(ax7d, "on");
ax7d.GridAlpha = 0.25;

pTemp = plot(ax7d, simPulseRC.t_min, simPulseRC.T_pack, "-", Color=oiVermillion, ...
    LineWidth=2.4, DisplayName="Pack Temp. $T_{\mathrm{pack}}(t)$ [$^\circ\mathrm{C}$]");
yline(ax7d, 25.0, ":", Color=oiGrey, LineWidth=1.1, HandleVisibility="off");
text(ax7d, simPulseRC.t_min(end) - 0.15, simPulseRC.T_pack(end) - 3.2, ...
    sprintf("$\\Delta T = +%.1f^\\circ\\mathrm{C}$", simPulseRC.T_pack(end) - simPulseRC.T_pack(1)), ...
    Interpreter="latex", FontSize=8.8, Color=oiVermillion, HorizontalAlignment="right", ...
    BackgroundColor="w", EdgeColor=oiVermillion, LineWidth=0.5, Margin=2);

ylabel(ax7d, "Pack Temperature $T_{\mathrm{pack}}\;[^\circ\mathrm{C}]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax7d, [23, max(48, ceil(simPulseRC.T_pack(end)) + 5)]);
ax7d.YColor = oiVermillion;

yyaxis(ax7d, "right");
pJoule = plot(ax7d, simPulseRC.t_min, simPulseRC.P_joule_R0, "-", Color=oiBlue, ...
    LineWidth=1.7, DisplayName="Ohmic Loss $I^2 R_0$ [W]");
ylabel(ax7d, "Ohmic Joule Loss $I^2 R_0\;[\mathrm{W}]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax7d, [0, max(16, ceil(max(simPulseRC.P_joule_R0)) + 3)]);
ax7d.YColor = oiBlue;
ax7d.TickDir = "out";

yyaxis(ax7d, "left");
ax7d.TickDir = "out";
xlabel(ax7d, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=10.5);
title(ax7d, "(d) Stage B Thermal Rise \& Ohmic Heating ($hA = 0.45\;\mathrm{W/K}$)", ...
    Interpreter="latex", FontSize=11.0);
xlim(ax7d, [0, simPulseRC.t_min(end) + 0.5]);
lgd7d = legend(ax7d, [pTemp, pJoule], Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=8.2, Box="on");
lgd7d.Location = "northoutside";
set(ax7d, TickLabelInterpreter="latex", FontSize=9.5, Box="on");

exportFigurePair(fig7, figDir, "fig07_ode45_vs_simscape_battery");

% Keep quad_lipo_companion.slx and fig7 cleanly brought to the foreground
open_system(mdlName);
figure(fig7);
drawnow;

fprintf("Saved Figure 7 (600 DPI PNG + vector PDF) to:\n  %s\n", figDir);

%% Local Helper Functions
function res = runSimscapeMission(mdlName, missionMode, stageMode, pDrone, bp)
%RUNSIMSCAPEMISSION Configure and simulate quad_lipo_companion.slx cleanly.
switch missionMode
    case "hover_std"
        modeId = 1;
    case "hover_thermal"
        modeId = 2;
    case "climb_pulse"
        modeId = 3;
    otherwise
        error("run_simscape_crosscheck:InvalidMission", ...
            "Unsupported mission_mode '%s'.", missionMode);
end

battBlk = mdlName + "/LiPo_Battery";
switch stageMode
    case "stageA"
        set_param(battBlk, prm_dyn="simscape.enum.tablebattery.prm_dyn.off");
        hAConv = 1e6; % Hold strictly isothermal at 25 deg C for Stage A
    case "stageB"
        set_param(battBlk, prm_dyn="simscape.enum.tablebattery.prm_dyn.rc1");
        hAConv = bp.hA_conv;
    otherwise
        error("run_simscape_crosscheck:InvalidStage", ...
            "Unsupported stageMode '%s'.", stageMode);
end

% Exact initial current I_init for smooth zero-transient t = 0 initialization
pwr0 = drone.momentum_power(pDrone.W, pDrone, v_c=0);
voc0 = bp.v_oc_pack(end);
I_init_val = (voc0 - sqrt(voc0^2 - 4*bp.R0_pack*pwr0.P_elec))/(2*bp.R0_pack);

simIn = Simulink.SimulationInput(mdlName);
simIn = setVariable(simIn, "mission_mode_id", modeId, Workspace=mdlName);
simIn = setVariable(simIn, "I_init", I_init_val, Workspace=mdlName);
simIn = setVariable(simIn, "hA_conv_sim", hAConv, Workspace=mdlName);

out = sim(simIn);

vtTs = out.logsout.getElement("V_term").Values;
ipTs = out.logsout.getElement("I_pack").Values;
socTs = out.logsout.getElement("SoC").Values;
peTs = out.logsout.getElement("P_elec").Values;
tpTs = out.logsout.getElement("T_pack").Values;

tS = vtTs.Time;
res = struct( ...
    "t_s", tS, ...
    "t_min", tS/60, ...
    "t_end_s", tS(end), ...
    "t_end_min", tS(end)/60, ...
    "V_term", vtTs.Data, ...
    "I_pack", ipTs.Data, ...
    "SoC", socTs.Data, ...
    "P_elec", peTs.Data, ...
    "T_pack", tpTs.Data, ...
    "P_joule_R0", (ipTs.Data.^2)*bp.R0_pack);
end

function pm = computeParityMetrics(odeRes, simRes)
%COMPUTEPARITYMETRICS Interpolate ODE45 & Simscape onto a common grid.
tCommonEnd = min(odeRes.t_end_s, simRes.t_end_s);
tGrid = linspace(0, tCommonEnd, 1200)';

[tOdeU, iaO] = unique(odeRes.t_s);
[tSimU, iaS] = unique(simRes.t_s);

vOde = interp1(tOdeU, odeRes.V_term(iaO), tGrid, "linear");
vSim = interp1(tSimU, simRes.V_term(iaS), tGrid, "linear");
sOde = interp1(tOdeU, odeRes.SoC(iaO), tGrid, "linear");
sSim = interp1(tSimU, simRes.SoC(iaS), tGrid, "linear");

vDiff_mV = 1e3*(vOde - vSim);
socDiff_pct = 100*(sOde - sSim);

pm = struct( ...
    "t_grid", tGrid, ...
    "v_diff_mV", vDiff_mV, ...
    "rms_V_mV", sqrt(mean(vDiff_mV.^2)), ...
    "max_V_mV", max(abs(vDiff_mV)), ...
    "rms_SoC_pct", sqrt(mean(socDiff_pct.^2)), ...
    "dt_end_min", abs(odeRes.t_end_min - simRes.t_end_min));
end

function exportFigurePair(figHandle, outputDir, baseName)
%EXPORTFIGUREPAIR Export figure as 600 DPI PNG and vector PDF.
pngFile = fullfile(outputDir, baseName + ".png");
pdfFile = fullfile(outputDir, baseName + ".pdf");
exportgraphics(figHandle, pngFile, Resolution=600);
exportgraphics(figHandle, pdfFile, ContentType="vector");
end
