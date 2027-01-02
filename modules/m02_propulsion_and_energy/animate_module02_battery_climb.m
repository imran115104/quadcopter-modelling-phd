function animate_module02_battery_climb(exportMode)
%ANIMATE_MODULE02_BATTERY_CLIMB Render 16:9 & 9:16 Stage B battery climb videos.
%   ANIMATE_MODULE02_BATTERY_CLIMB() runs the verified Simscape Battery
%   Stage B pulsed-climb mission (0.90 kg thermal drone, 20-second 2 m/s
%   climbs at 30-50 s and 210-230 s, cutting off at 3.50 min under 1-RC
%   polarization vs. 6.50 min pure-R0) and exports:
%     1) Widescreen 16:9:
%        - figures/m02_live_battery_climb_16x9.mp4 (1920x1080, 30 fps, 10 s)
%        - figures/m02_poster_plate.png            (16x9 in @ 300 DPI)
%     2) Mobile 9:16 Reels/TikTok:
%        - figures/m02_vertical_reels_tiktok.mp4   (1080x1920, 30 fps, 10 s)
%        - figures/m02_vertical_cover.png          (high-contrast cover)
%
%   ANIMATE_MODULE02_BATTERY_CLIMB(MODE) selects "all" (default),
%   "widescreen", or "vertical".

arguments
    exportMode (1,1) string {mustBeMember(exportMode, ["all", "widescreen", "vertical"])} = "all"
end

%% 1. Environment, Paths & Okabe-Ito Palette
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

pal = struct( ...
    "blue",       [0.000, 0.447, 0.698], ... % #0072B2 Pure-R0 / Joule / Cool
    "vermillion", [0.835, 0.369, 0.000], ... % #D55E00 Stage B 1-RC / Cutoff
    "green",      [0.000, 0.620, 0.451], ... % #009E73 Rebound / Safe
    "orange",     [0.902, 0.624, 0.000], ... % #E69F00 Warm Amber / Front rotors
    "sky",        [0.337, 0.706, 0.914], ... % #56B4E9 Rear rotors / Downwash
    "purple",     [0.800, 0.475, 0.655], ... % #CC79A7
    "charcoal",   [0.160, 0.180, 0.210], ...
    "black",      [0.080, 0.080, 0.080], ...
    "grey",       [0.560, 0.560, 0.560]);

%% 2. Run Verified Simscape Stage B & Pure-R0 Pulsed-Climb Data
data = loadVerifiedStageBData(scriptDir);

fprintf("Loaded verified Stage B data: 1-RC cutoff = %.2f min (SoC = %.1f%%, P_elec = %.1f W, I^2R0 = %.2f W), Pure-R0 = %.2f min, Delta T = +%.1f C.\n", ...
    data.simRC.t_end_min, 100*data.simRC.SoC(end), data.simRC.P_elec(end), ...
    data.simRC.P_joule_R0(end), data.simR0.t_end_min, ...
    data.simRC.T_pack(end) - data.simRC.T_pack(1));

%% 3. Widescreen 16:9 Export + Dedicated 300 DPI Poster Plate
if exportMode == "all" || exportMode == "widescreen"
    renderWidescreen16x9(data, pal, figDir);
end

%% 4. Mobile 9:16 Reels/TikTok Export + Cover Image
if exportMode == "all" || exportMode == "vertical"
    renderVertical9x16(data, pal, figDir);
end
end

%% ========================================================================
%  SIMSCAPE DATA LOADER & 10-SECOND ANIMATION TIMELINE
%  ========================================================================
function data = loadVerifiedStageBData(scriptDir)
%LOADVERIFIEDSTAGEBDATA Run quad_lipo_companion.slx for Pure-R0 & Stage B 1-RC.
mdlName = "quad_lipo_companion";
mdlPath = fullfile(scriptDir, mdlName + ".slx");
if ~exist(mdlPath, "file")
    build_lipo_simscape_model();
end
if ~bdIsLoaded(mdlName)
    load_system(mdlPath);
end

pThm = drone.params("thermal");
bp = drone.lipo_pack_params();

simR0 = runPulseSim(mdlName, "stageA", pThm, bp);
simRC = runPulseSim(mdlName, "stageB", pThm, bp);

% 10-second, 30 fps (300 frames) story-paced timeline:
%   Frames   1.. 36 (0.0-1.2 s): t_sim =   0 ->  30 s (hover warm-up)
%   Frames  37..108 (1.2-3.6 s): t_sim =  30 ->  50 s (Pulse 1: 2 m/s climb!)
%   Frames 109..156 (3.6-5.2 s): t_sim =  50 ->  90 s (rebound & recovery)
%   Frames 157..246 (5.2-8.2 s): t_sim =  90 -> 210 s (cruise heating to cutoff)
%   Frames 247..300 (8.2-10.0s): t_sim = 210 s hold   (9.90 V CUTOFF FLASH + Pure-R0 reveal)
fps = 30;
numFrames = 300;
tAnim = (0:(numFrames - 1))/fps;
tSimAnim = zeros(1, numFrames);
tSimR0Reveal = zeros(1, numFrames);
isCutoffHold = false(1, numFrames);

tCutRC = simRC.t_end_s; % ~210.0 s (3.50 min)
tCutR0 = simR0.t_end_s; % ~390.0 s (6.50 min)

for k = 1:numFrames
    ta = tAnim(k);
    if ta <= 1.2
        ts = 30.0*(ta/1.2);
        tSimAnim(k) = ts;
        tSimR0Reveal(k) = ts;
    elseif ta <= 3.6
        ts = 30.0 + 20.0*((ta - 1.2)/2.4);
        tSimAnim(k) = ts;
        tSimR0Reveal(k) = ts;
    elseif ta <= 5.2
        ts = 50.0 + 40.0*((ta - 3.6)/1.6);
        tSimAnim(k) = ts;
        tSimR0Reveal(k) = ts;
    elseif ta <= 8.2
        ts = 90.0 + (tCutRC - 90.0)*((ta - 5.2)/3.0);
        tSimAnim(k) = ts;
        tSimR0Reveal(k) = ts;
    else
        tSimAnim(k) = tCutRC;
        uHold = (ta - 8.2)/1.8;
        tSimR0Reveal(k) = tCutRC + (tCutR0 - tCutRC)*min(1.0, uHold/0.65);
        isCutoffHold(k) = true;
    end
end

% Interpolate exact Simscape traces onto the 300 animation frames using "last"
% so duplicate step timestamps resolve cleanly to post-step values.
[tRCu, iaRC] = unique(simRC.t_s, "last");
[tR0u, iaR0] = unique(simR0.t_s, "last");

V_rc = interp1(tRCu, simRC.V_term(iaRC), tSimAnim, "linear", simRC.V_term(end));
SoC_rc = interp1(tRCu, simRC.SoC(iaRC), tSimAnim, "linear", simRC.SoC(end));
T_rc = interp1(tRCu, simRC.T_pack(iaRC), tSimAnim, "linear", simRC.T_pack(end));
P_elec = interp1(tRCu, simRC.P_elec(iaRC), tSimAnim, "linear", simRC.P_elec(end));
P_joule = interp1(tRCu, simRC.P_joule_R0(iaRC), tSimAnim, "linear", simRC.P_joule_R0(end));
V_r0_at_rc = interp1(tR0u, simR0.V_term(iaR0), tSimAnim, "linear", simR0.V_term(end));

% Pin every cutoff-hold frame to the exact terminal Simscape sample so the
% footer I^2*R0 readout matches the final climb-onset peak (~11.7 W).
V_rc(isCutoffHold) = simRC.V_term(end);
SoC_rc(isCutoffHold) = simRC.SoC(end);
T_rc(isCutoffHold) = simRC.T_pack(end);
P_elec(isCutoffHold) = simRC.P_elec(end);
P_joule(isCutoffHold) = simRC.P_joule_R0(end);

% Exact climb rate vc(t) & stylized 3D vertical altitude for clear visual climb
vcAnim = zeros(1, numFrames);
zVis = zeros(1, numFrames);
zBase = 2.0;
for k = 1:numFrames
    ts = tSimAnim(k);
    if (ts >= 30.0 && ts <= 50.0) || isCutoffHold(k)
        vcAnim(k) = 2.0;
    else
        vcAnim(k) = 0.0;
    end
    if ts < 30.0
        zVis(k) = zBase + 0.08*sin(0.2*ts);
    elseif ts <= 50.0
        u = (ts - 30.0)/20.0;
        zVis(k) = zBase + 4.4*u;
    elseif ts < 209.5
        zVis(k) = zBase + 4.4 + 0.08*sin(0.15*(ts - 50.0));
    else
        % Slight pulse-2 climb onset nudge then cutoff sag
        u2 = min(1.0, max(0.0, (tAnim(k) - 8.2)/1.8));
        zVis(k) = zBase + 4.4 + 0.35*sin(pi*min(u2*2.5, 1.0)) - 0.55*max(0, u2 - 0.3);
    end
end

% Pulse 1 exact dip & rebound diagnostics
mP1 = (simRC.t_s >= 30) & (simRC.t_s <= 50);
vMinRC1 = min(simRC.V_term(mP1));
vMinR01 = min(simR0.V_term((simR0.t_s >= 30) & (simR0.t_s <= 50)));
dipP1_mV = 1e3*(vMinR01 - vMinRC1);
mPost1 = (simRC.t_s >= 50.2) & (simRC.t_s <= 60.0);
reboundP1_mV = 1e3*(max(simRC.V_term(mPost1)) - vMinRC1);

data = struct( ...
    "fps", fps, ...
    "numFrames", numFrames, ...
    "tAnim", tAnim, ...
    "tSimAnim", tSimAnim, ...
    "tSimR0Reveal", tSimR0Reveal, ...
    "isCutoffHold", isCutoffHold, ...
    "V_rc", V_rc, ...
    "V_r0_at_rc", V_r0_at_rc, ...
    "SoC_rc", SoC_rc, ...
    "T_rc", T_rc, ...
    "P_elec", P_elec, ...
    "P_joule", P_joule, ...
    "vcAnim", vcAnim, ...
    "zVis", zVis, ...
    "simRC", simRC, ...
    "simR0", simR0, ...
    "bp", bp, ...
    "pThm", pThm, ...
    "dipP1_mV", dipP1_mV, ...
    "reboundP1_mV", reboundP1_mV, ...
    "T_min", 25.0, ...
    "T_max", max(33.6, simRC.T_pack(end)));
end

function res = runPulseSim(mdlName, stageMode, pThm, bp)
%RUNPULSESIM Execute quad_lipo_companion.slx for climb_pulse mission.
battBlk = mdlName + "/LiPo_Battery";
if stageMode == "stageA"
    set_param(battBlk, prm_dyn="simscape.enum.tablebattery.prm_dyn.off");
    hA = 1e6;
else
    set_param(battBlk, prm_dyn="simscape.enum.tablebattery.prm_dyn.rc1");
    hA = bp.hA_conv;
end

pwr0 = drone.momentum_power(pThm.W, pThm, v_c=0);
voc0 = bp.v_oc_pack(end);
I_init_val = (voc0 - sqrt(voc0^2 - 4*bp.R0_pack*pwr0.P_elec))/(2*bp.R0_pack);

simIn = Simulink.SimulationInput(mdlName);
simIn = setVariable(simIn, "mission_mode_id", 3, Workspace=mdlName);
simIn = setVariable(simIn, "I_init", I_init_val, Workspace=mdlName);
simIn = setVariable(simIn, "hA_conv_sim", hA, Workspace=mdlName);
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

%% ========================================================================
%  EXPORT 1: WIDESCREEN 16:9 (1920x1080) + DEDICATED 300 DPI POSTER PLATE
%  ========================================================================
function renderWidescreen16x9(data, pal, figDir)
%RENDERWIDESCREEN16X9 Render 1080p 16:9 video and 16x9 in 300 DPI poster plate.
mp4Path = fullfile(figDir, "m02_live_battery_climb_16x9.mp4");
posterPath = fullfile(figDir, "m02_poster_plate.png");

[figLive, gfxLive] = buildWidescreenCanvas(data, pal, false);

vw = VideoWriter(mp4Path, "MPEG-4");
vw.FrameRate = data.fps;
vw.Quality = 95;
open(vw);

fprintf("Rendering 16:9 1080p video (%d frames) to:\n  %s\n", data.numFrames, mp4Path);
try
    for k = 1:data.numFrames
        updateWidescreenFrame(k, data, gfxLive, pal, false);
        drawnow;

        fr = getframe(figLive);
        rgb = fr.cdata;
        if size(rgb, 1) ~= 1080 || size(rgb, 2) ~= 1920
            rgb = imresize(rgb, [1080, 1920], "lanczos3");
        end
        writeVideo(vw, rgb);
    end
catch ME
    close(vw);
    rethrow(ME);
end
close(vw);

% Set live figure to crisp summary frame (cutoff contrast) and keep open
heroIdx = 285;
updateWidescreenFrame(heroIdx, data, gfxLive, pal, true);
drawnow;

% Dedicated 16x9 in poster export (+2 pt typography, 300 DPI, zero overlap)
[figPoster, gfxPoster] = buildWidescreenCanvas(data, pal, true);
updateWidescreenFrame(heroIdx, data, gfxPoster, pal, true);
drawnow;
exportgraphics(figPoster, posterPath, Resolution=300);
close(figPoster);

figure(figLive);
drawnow;

mp4Info = dir(mp4Path);
posterInfo = dir(posterPath);
fprintf("16:9 Export complete:\n  MP4:    %s (%.2f MB)\n  Poster: %s (%.2f MB)\n", ...
    mp4Path, mp4Info.bytes/1e6, posterPath, posterInfo.bytes/1e6);
end

function [fig, g] = buildWidescreenCanvas(data, pal, isPoster)
%BUILDWIDESCREENCANVAS Construct 16:9 dashboard (live video or +2pt poster).
if isPoster
    fsBump = 2.0;
    fig = figure(Visible="off", Color="w", Units="inches", Position=[0.4, 0.4, 16.0, 9.0]);
else
    fsBump = 0.0;
    scr = get(groot, "ScreenSize");
    winW = min(1536, round(0.86*scr(3)));
    winH = round(winW*9/16);
    if winH > round(0.84*scr(4))
        winH = round(0.84*scr(4));
        winW = round(winH*16/9);
    end
    fig = figure( ...
        Name="Module 02 - Live 3D Thermal Battery & Climb Dashboard (16:9)", ...
        Color="w", Units="pixels", ...
        Position=[round((scr(3)-winW)/2), round((scr(4)-winH)/2), winW, winH]);
end

fsTitle  = 10.4 + fsBump;
fsSg     = 11.8 + fsBump;
fsAxis   = 9.5 + fsBump;
fsTick   = 8.8 + fsBump;
fsLegend = 8.0 + fsBump;
fsAnnot  = 8.2 + fsBump;
fsFooter = 8.8 + fsBump;

tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact", ...
    OuterPosition=[0.012, 0.068, 0.950, 0.880]);

sgHandle = sgtitle(fig, ...
    "Stage B Electro-Thermal Pulsed Climb ($0.90\;\mathrm{kg}$): $V_{\mathrm{term}}(t) = V_{\mathrm{oc}} - I R_0 - V_{\mathrm{RC}}$", ...
    Interpreter="latex", FontSize=fsSg, Color=pal.black);

hFooter = annotation(fig, "textbox", [0.014, 0.009, 0.972, 0.048], ...
    String="Initializing telemetry...", Interpreter="none", ...
    FontName="Consolas", FontSize=fsFooter, Color=pal.black, ...
    HorizontalAlignment="center", VerticalAlignment="middle", ...
    BackgroundColor=[0.955, 0.965, 0.980], EdgeColor=[0.70, 0.75, 0.82], ...
    LineWidth=0.9, Margin=2);

%% Left Panel ([2 1]): 3D Quadcopter with Glowing Thermal Pack + Downwash
ax3d = nexttile(tl, 1, [2, 1]);
hold(ax3d, "on");
grid(ax3d, "on");
ax3d.GridAlpha = 0.22;
set(ax3d, Color="w", TickLabelInterpreter="latex", FontSize=fsTick, Box="on");

padAng = linspace(0, 2*pi, 80);
patch(1.30*cos(padAng), 1.30*sin(padAng), zeros(size(padAng)), ...
    [0.95, 0.96, 0.97], Parent=ax3d, EdgeColor=[0.72, 0.74, 0.76], ...
    LineWidth=1.1, FaceLighting="none", HandleVisibility="off");
shAng = linspace(0, 2*pi, 48);
hShadow = patch(0.72*cos(shAng), 0.72*sin(shAng), 0.015*ones(size(shAng)), ...
    [0.45, 0.48, 0.52], Parent=ax3d, FaceAlpha=0.30, EdgeColor="none", ...
    FaceLighting="none", HandleVisibility="off");
hDropLine = plot3(ax3d, [0, 0], [0, 0], [0.015, 2.0], "--", Color=pal.grey, ...
    LineWidth=1.2, HandleVisibility="off");

% Single hgtransform quadcopter + glowing thermal battery pack + 4 downwash jets
skidH = 0.24;
[droneTf, rotorTfs, hBattPatch, hBattGlow, armTips] = buildThermalQuadcopter( ...
    ax3d, pal.charcoal, pal.orange, pal.sky, pal.vermillion, pal.black, skidH);
lighting(ax3d, "gouraud");
camlight(ax3d, "headlight");
light(ax3d, Position=[5, -5, 13], Style="local", Color=[0.72, 0.72, 0.75]);

% 4 rotor downwash quiver3 arrows + animated streak particles scaling with P_elec
hDownwash = gobjects(1, 4);
hParticles = gobjects(1, 4);
for r = 1:4
    hDownwash(r) = quiver3(ax3d, armTips(1, r), armTips(2, r), 2.0, 0, 0, -1.0, 0, ...
        Color=pal.sky, LineWidth=2.4, MaxHeadSize=0.55, HandleVisibility="off");
    hParticles(r) = plot3(ax3d, armTips(1, r), armTips(2, r), 1.0, "v", ...
        MarkerSize=6, MarkerFaceColor=pal.blue, MarkerEdgeColor="none", HandleVisibility="off");
end

% Compact thermal pack badge pinned top-left of 3D view
hThermBadge = text(ax3d, 0.03, 0.97, "", Units="normalized", Interpreter="latex", ...
    FontSize=fsAnnot, Color=pal.black, VerticalAlignment="top", ...
    BackgroundColor="w", EdgeColor=pal.blue, LineWidth=0.8, Margin=3);

% Sleek 1-line model-chain architecture pill at top-right of Panel (a)
text(ax3d, 0.97, 0.97, ...
    "Glauert Power $\rightarrow$ 1-RC Pack $\rightarrow$ Lumped Thermal", ...
    Units="normalized", Interpreter="latex", FontSize=fsAnnot - 0.5, ...
    Color=pal.charcoal, HorizontalAlignment="right", VerticalAlignment="top", ...
    BackgroundColor=[0.965, 0.975, 0.990], EdgeColor=[0.74, 0.78, 0.84], ...
    LineWidth=0.7, Margin=2.5);

% Cutoff flash banner inside 3D stage (visible only during cutoff hold)
hCutoffBanner3d = text(ax3d, 0.50, 0.10, ...
    "\textbf{9.90 V CUTOFF AT 3.50 min --- 78.6\% SoC STRANDED!}", ...
    Units="normalized", Interpreter="latex", FontSize=fsAnnot + 0.6, ...
    Color="w", HorizontalAlignment="center", VerticalAlignment="middle", ...
    BackgroundColor=pal.vermillion, EdgeColor=pal.black, LineWidth=1.0, ...
    Margin=4, Visible="off");

xlabel(ax3d, "$X_{\mathcal{I}}\;[\mathrm{m}]$", Interpreter="latex", FontSize=fsAxis);
ylabel(ax3d, "$Y_{\mathcal{I}}\;[\mathrm{m}]$", Interpreter="latex", FontSize=fsAxis);
zlabel(ax3d, "Visual Climb Height $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=fsAxis);
title(ax3d, "(a) Live 3D Thermal Drone, Battery Pack Glow \& Downwash", ...
    Interpreter="latex", FontSize=fsTitle);
xlim(ax3d, [-1.9, 1.9]);
ylim(ax3d, [-1.9, 1.9]);
zlim(ax3d, [0, 8.6]);
xticks(ax3d, [-1, 0, 1]);
yticks(ax3d, [-1, 0, 1]);
view(ax3d, [-34, 18]);

%% Top-Right Panel: Live Pack Terminal Voltage (Pure-R0 vs Stage B 1-RC)
axV = nexttile(tl, 2);
hold(axV, "on");
grid(axV, "on");
axV.GridAlpha = 0.24;

% Shaded 2 m/s climb pulse bands ([0.5-0.83], [3.5-3.83], [6.5-6.83] min)
pulseMin = [30, 50; 210, 230; 390, 410]/60;
for pIdx = 1:3
    patch([pulseMin(pIdx, 1), pulseMin(pIdx, 2), pulseMin(pIdx, 2), pulseMin(pIdx, 1)], ...
        [9.65, 9.65, 12.1, 12.1], [1.0, 0.94, 0.86], Parent=axV, ...
        EdgeColor="none", FaceAlpha=0.65, HandleVisibility="off");
end
yline(axV, data.bp.V_cutoff_pack, ":", Color=pal.vermillion, LineWidth=1.5, ...
    HandleVisibility="off");
text(axV, 6.72, 9.81, "Cutoff $9.90\;\mathrm{V}$ ($3.30\;\mathrm{V/cell}$)", ...
    Interpreter="latex", FontSize=fsAnnot - 0.4, Color=pal.vermillion, ...
    HorizontalAlignment="right");

% Faint guide curves + animated Pure-R0 & Stage B 1-RC curves
plot(axV, data.simR0.t_min, data.simR0.V_term, ":", Color=[0.78, 0.84, 0.90], ...
    LineWidth=1.0, HandleVisibility="off");
hLineR0 = plot(axV, NaN, NaN, "--", Color=pal.blue, LineWidth=2.1, ...
    DisplayName="Ideal Pure-$R_0$ ($6.50\;\mathrm{min}$)");
hLineRC = plot(axV, NaN, NaN, "-", Color=pal.vermillion, LineWidth=2.5, ...
    DisplayName="Real Stage B 1-RC ($3.50\;\mathrm{min}$)");
hDotRC = plot(axV, 0, data.V_rc(1), "o", MarkerSize=8, ...
    MarkerFaceColor=pal.vermillion, MarkerEdgeColor="w", LineWidth=1.4, ...
    HandleVisibility="off");
hFlashRing = plot(axV, 3.50, 9.90, "o", MarkerSize=16, Color=pal.vermillion, ...
    LineWidth=2.4, HandleVisibility="off", Visible="off");

% Dynamic callouts for -387.5 mV dip, +229.7 mV rebound, and 3.50 min cutoff
hDipLbl = text(axV, 1.05, 10.22, ["Pulse 1 dip:", sprintf("$-%.1f\\;\\mathrm{mV}$ vs. $R_0$", data.dipP1_mV)], ...
    Interpreter="latex", FontSize=fsAnnot - 0.4, Color=pal.vermillion, ...
    BackgroundColor="w", EdgeColor=pal.vermillion, LineWidth=0.5, Margin=1.5, Visible="off");
hRebLbl = text(axV, 1.25, 11.42, ["Rebound:", sprintf("$+%.1f\\;\\mathrm{mV}$", data.reboundP1_mV)], ...
    Interpreter="latex", FontSize=fsAnnot - 0.4, Color=pal.green, ...
    BackgroundColor="w", EdgeColor=pal.green, LineWidth=0.5, Margin=1.5, Visible="off");
hCutLbl = text(axV, 3.68, 10.95, ...
    ["\textbf{9.90 V Cutoff @ 3.50 min}", "$78.6\%$ SoC stranded!"], ...
    Interpreter="latex", FontSize=fsAnnot - 0.2, Color=pal.vermillion, ...
    BackgroundColor=[1.0, 0.95, 0.93], EdgeColor=pal.vermillion, LineWidth=0.9, ...
    Margin=2.5, Visible="off");

xlabel(axV, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=fsAxis);
ylabel(axV, "Pack Voltage $V_{\mathrm{term}}\;[\mathrm{V}]$", Interpreter="latex", FontSize=fsAxis);
title(axV, "(b) Terminal Voltage: Pure-$R_0$ vs. Stage B 1-RC Polarization", ...
    Interpreter="latex", FontSize=fsTitle);
xlim(axV, [0, 6.85]);
ylim(axV, [9.68, 12.08]);
lgdV = legend(axV, Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=fsLegend, Box="on");
lgdV.Location = "northoutside";
set(axV, TickLabelInterpreter="latex", FontSize=fsTick, Box="on");

%% Bottom-Right Panel: Live Pack Temperature & Ohmic Joule Heat
axT = nexttile(tl, 4);
yyaxis(axT, "left");
hold(axT, "on");
grid(axT, "on");
axT.GridAlpha = 0.24;

yline(axT, 25.0, ":", Color=pal.grey, LineWidth=1.0, HandleVisibility="off");
hLineTemp = plot(axT, NaN, NaN, "-", Color=pal.vermillion, LineWidth=2.5, ...
    DisplayName="Pack Temp. $T_{\mathrm{pack}}(t)$ [$^\circ\mathrm{C}$]");
hDotTemp = plot(axT, 0, 25.0, "o", MarkerSize=8, MarkerFaceColor=pal.orange, ...
    MarkerEdgeColor=pal.black, LineWidth=1.2, HandleVisibility="off");
ylabel(axT, "Pack Temp. $T_{\mathrm{pack}}\;[^\circ\mathrm{C}]$", ...
    Interpreter="latex", FontSize=fsAxis);
ylim(axT, [23.5, 36.5]);
axT.YColor = pal.vermillion;
axT.TickDir = "out";

yyaxis(axT, "right");
hLineJoule = plot(axT, NaN, NaN, "-", Color=pal.blue, LineWidth=1.9, ...
    DisplayName="Ohmic Loss $I^2 R_0$ [W]");
hDotJoule = plot(axT, 0, data.P_joule(1), "s", MarkerSize=7, ...
    MarkerFaceColor=pal.blue, MarkerEdgeColor="w", LineWidth=1.1, HandleVisibility="off");
ylabel(axT, "Joule Heat $I^2 R_0\;[\mathrm{W}]$", Interpreter="latex", FontSize=fsAxis);
ylim(axT, [0, 13.5]);
yticks(axT, 0:2:12);
axT.YColor = pal.blue;
axT.YAxis(2).TickLabelInterpreter = "latex";
axT.TickDir = "out";

yyaxis(axT, "left");
xlabel(axT, "Flight Time $t\;[\mathrm{min}]$", Interpreter="latex", FontSize=fsAxis);
title(axT, "(c) Pack Thermal Rise ($25.0 \to 33.5^\circ\mathrm{C}$) \& Ohmic Heating", ...
    Interpreter="latex", FontSize=fsTitle);
xlim(axT, [0, 3.85]);
lgdT = legend(axT, [hLineTemp, hLineJoule], Orientation="horizontal", NumColumns=2, ...
    Interpreter="latex", FontSize=fsLegend, Box="on");
lgdT.Location = "northoutside";
set(axT, TickLabelInterpreter="latex", FontSize=fsTick, Box="on", TickDir="out");

% Add compact horizontal Pack Glow Scale legend strip cleanly inside Panel (a)
drawnow;
ax3Pos = ax3d.Position;
glowPos = [ax3Pos(1) + 0.03*ax3Pos(3), ax3Pos(2) + 0.775*ax3Pos(4), ...
    0.34*ax3Pos(3), 0.028*ax3Pos(4)];
axGlow = axes(fig, Position=glowPos);
nGrad = 128;
tGrad = linspace(25.0, 34.0, nGrad);
rgbStrip = zeros(1, nGrad, 3);
for j = 1:nGrad
    rgbStrip(1, j, :) = thermalColor(tGrad(j), 25.0, 34.0);
end
image(axGlow, [25.0, 34.0], [0, 1], rgbStrip);
set(axGlow, YTick=[], XTick=[25, 29, 34], ...
    XTickLabel={"$25^\circ\mathrm{C}$", "$29^\circ\mathrm{C}$", "$34^\circ\mathrm{C}$"}, ...
    TickLabelInterpreter="latex", FontSize=fsAnnot - 1.0, Box="on", ...
    LineWidth=0.6, TickDir="out");
title(axGlow, "Pack Glow Scale", Interpreter="latex", FontSize=fsAnnot - 0.6, ...
    Color=pal.charcoal);

g = struct( ...
    "sgHandle", sgHandle, "hFooter", hFooter, ...
    "droneTf", droneTf, "rotorTfs", rotorTfs, ...
    "hBattPatch", hBattPatch, "hBattGlow", hBattGlow, "armTips", armTips, ...
    "hShadow", hShadow, "shAng", shAng, "hDropLine", hDropLine, ...
    "hDownwash", hDownwash, "hParticles", hParticles, ...
    "hThermBadge", hThermBadge, "hCutoffBanner3d", hCutoffBanner3d, ...
    "hLineR0", hLineR0, "hLineRC", hLineRC, "hDotRC", hDotRC, "hFlashRing", hFlashRing, ...
    "hDipLbl", hDipLbl, "hRebLbl", hRebLbl, "hCutLbl", hCutLbl, ...
    "hLineTemp", hLineTemp, "hDotTemp", hDotTemp, ...
    "hLineJoule", hLineJoule, "hDotJoule", hDotJoule, ...
    "skidH", skidH);
end

function updateWidescreenFrame(k, data, g, pal, isStaticPoster)
%UPDATEWIDESCREENFRAME Update all 16:9 3D, thermal, voltage, and HUD handles.
ts = data.tSimAnim(k);
tMin = ts/60;
vc = data.vcAnim(k);
vrc = data.V_rc(k);
vr0 = data.V_r0_at_rc(k);
socPct = 100*data.SoC_rc(k);
tPack = data.T_rc(k);
pElec = data.P_elec(k);
pJoule = data.P_joule(k);
zk = data.zVis(k);
isCut = data.isCutoffHold(k);

% 1) Monospaced footer HUD
if isCut
    statusStr = "CUTOFF 9.90V! ";
elseif vc > 0.5
    statusStr = "CLIMB 2.0 m/s ";
else
    statusStr = "THERMAL HOVER ";
end
g.hFooter.String = sprintf( ...
    "[%s] | t=%4.2f min | v_c=%3.1f m/s | V_1RC=%5.2f V | V_R0=%5.2f V | SoC=%4.1f%% | T_pack=%4.1f C | I^2R0=%4.1f W", ...
    statusStr, tMin, vc, vrc, vr0, socPct, tPack, pJoule);

% 2) 3D quadcopter hgtransform + spinning rotors + thermal battery color glow
zCoM = zk + g.skidH;
g.droneTf.Matrix = makehgtform("translate", [0, 0, zCoM]);

spinBase = 18.0*data.tAnim(k) + 6.0*(vc > 0.5)*data.tAnim(k);
for r = 1:4
    dirSign = 1 - 2*mod(r, 2);
    g.rotorTfs(r).Matrix = makehgtform("zrotate", dirSign*spinBase + r*pi/4);
end

thermCol = thermalColor(tPack, data.T_min, data.T_max);
set(g.hBattPatch, FaceColor=thermCol);
set(g.hBattGlow, FaceColor=thermCol, FaceAlpha=0.22 + 0.18*((tPack - data.T_min)/max(1, data.T_max - data.T_min)));

shScale = 1.0 + 0.04*zk;
set(g.hShadow, XData=0.72*shScale*cos(g.shAng), YData=0.72*shScale*sin(g.shAng), ...
    FaceAlpha=max(0.14, 0.34 - 0.025*zk));
set(g.hDropLine, ZData=[0.015, zCoM]);

% Downwash arrows & animated falling particles scaled with P_elec
pNorm = min(max((pElec - 75.0)/35.0, 0.25), 1.25);
dwLen = 0.85 + 1.15*pNorm;
dwCol = (1 - min(pNorm, 1)*0.65)*pal.sky + min(pNorm, 1)*0.65*pal.blue;
for r = 1:4
    tx = g.armTips(1, r);
    ty = g.armTips(2, r);
    set(g.hDownwash(r), XData=tx, YData=ty, ZData=zCoM - 0.02, ...
        UData=0, VData=0, WData=-dwLen, Color=dwCol, LineWidth=1.8 + 1.6*pNorm);
    phaseDrop = mod(data.tAnim(k)*(2.4 + 1.8*pNorm) + 0.25*r, 1.0);
    set(g.hParticles(r), XData=tx, YData=ty, ZData=max(0.08, zCoM - 0.18 - phaseDrop*dwLen), ...
        MarkerFaceColor=dwCol, MarkerSize=5.0 + 2.5*pNorm);
end

g.hThermBadge.String = [ ...
    sprintf("Pack Temp: $%.1f^\\circ\\mathrm{C}$ ($+%.1f^\\circ\\mathrm{C}$)", tPack, tPack - 25.0), ...
    sprintf("$P_{\\mathrm{elec}} = %.1f\\;\\mathrm{W}$ $\\;|\\;$ SoC $= %.1f\\%%$", pElec, socPct)];
g.hThermBadge.EdgeColor = thermCol;

% 3) Voltage plot traces (exact Simscape data up to current sim time)
mRC = data.simRC.t_s <= ts + 1e-6;
if isStaticPoster
    mR0 = true(size(data.simR0.t_s));
else
    mR0 = data.simR0.t_s <= data.tSimR0Reveal(k) + 1e-6;
end
set(g.hLineRC, XData=data.simRC.t_min(mRC), YData=data.simRC.V_term(mRC));
set(g.hLineR0, XData=data.simR0.t_min(mR0), YData=data.simR0.V_term(mR0));
set(g.hDotRC, XData=tMin, YData=vrc);

% Progressive callouts (dip -> rebound -> cutoff flash)
g.hDipLbl.Visible = ternaryOnOff(ts >= 46.0 || isStaticPoster);
g.hRebLbl.Visible = ternaryOnOff(ts >= 55.0 || isStaticPoster);
if isCut || isStaticPoster
    flashOn = isStaticPoster || (mod(floor(data.tAnim(k)*6), 2) == 0);
    g.hCutLbl.Visible = "on";
    g.hCutoffBanner3d.Visible = ternaryOnOff(flashOn);
    g.hFlashRing.Visible = ternaryOnOff(flashOn);
else
    g.hCutLbl.Visible = "off";
    g.hCutoffBanner3d.Visible = "off";
    g.hFlashRing.Visible = "off";
end

% 4) Pack temperature & Joule heat traces
set(g.hLineTemp, XData=data.simRC.t_min(mRC), YData=data.simRC.T_pack(mRC));
set(g.hDotTemp, XData=tMin, YData=tPack);
set(g.hLineJoule, XData=data.simRC.t_min(mRC), YData=data.simRC.P_joule_R0(mRC));
set(g.hDotJoule, XData=tMin, YData=pJoule);
end

%% ========================================================================
%  EXPORT 2: MOBILE 9:16 REELS / TIKTOK (1080x1920) + COVER PNG
%  ========================================================================
function renderVertical9x16(data, pal, figDir)
%RENDERVERTICAL9X16 Render 1080x1920 Reels/TikTok vertical video + cover PNG.
mp4Vert = fullfile(figDir, "m02_vertical_reels_tiktok.mp4");
coverPng = fullfile(figDir, "m02_vertical_cover.png");

[figV, ly] = drone.init_vertical_canvas( ...
    Name="Module 02 - Mobile 9:16 Reels/TikTok Live Preview", ...
    BackgroundColor=[1, 1, 1], TargetHeightPx=880);

% Top bold hook title (zero mention of modules, PhD, or MATLAB)
annotation(figV, "textbox", ly.hook_box, ...
    String="Why One 20-Second Climb Cuts Drone Flight Time in Half", ...
    Interpreter="none", FontName="Segoe UI", FontWeight="bold", FontSize=16.5, ...
    Color=pal.black, HorizontalAlignment="center", VerticalAlignment="middle", ...
    EdgeColor="none", BackgroundColor="none");

% 3 Live KPI Cards (CLIMB | PACK VOLTAGE | PACK TEMP)
kpiColors = {pal.blue, pal.vermillion, pal.orange};
hKpi = gobjects(1, 3);
for i = 1:3
    hKpi(i) = annotation(figV, "textbox", ly.kpi_boxes(i, :), ...
        String="", Interpreter="none", FontName="Segoe UI", FontWeight="bold", ...
        FontSize=10.5, Color=pal.black, HorizontalAlignment="center", ...
        VerticalAlignment="middle", BackgroundColor=[0.965, 0.972, 0.985], ...
        EdgeColor=kpiColors{i}, LineWidth=1.6, Margin=2);
end

% Center 3D Drone Stage with Thermal Glow + Downwash
ax3v = axes(figV, Position=ly.ax3d_pos, Color="w");
hold(ax3v, "on");
grid(ax3v, "on");
ax3v.GridAlpha = 0.18;
set(ax3v, XTick=[], YTick=[], ZTick=[0, 3, 6], Box="off", FontName="Segoe UI", FontSize=9);

padAng = linspace(0, 2*pi, 64);
patch(1.25*cos(padAng), 1.25*sin(padAng), zeros(size(padAng)), ...
    [0.94, 0.95, 0.97], Parent=ax3v, EdgeColor=[0.74, 0.76, 0.78], ...
    FaceLighting="none");
shAng = linspace(0, 2*pi, 48);
hShV = patch(0.72*cos(shAng), 0.72*sin(shAng), 0.015*ones(size(shAng)), ...
    [0.45, 0.48, 0.52], Parent=ax3v, FaceAlpha=0.30, EdgeColor="none", ...
    FaceLighting="none");
hDropV = plot3(ax3v, [0, 0], [0, 0], [0.015, 2.0], "--", Color=pal.grey, LineWidth=1.2);

skidH = 0.24;
[droneTfV, rotorTfsV, hBattV, hGlowV, armTipsV] = buildThermalQuadcopter( ...
    ax3v, pal.charcoal, pal.orange, pal.sky, pal.vermillion, pal.black, skidH);
lighting(ax3v, "gouraud");
camlight(ax3v, "headlight");
light(ax3v, Position=[5, -5, 13], Style="local", Color=[0.72, 0.72, 0.75]);

hDwV = gobjects(1, 4);
for r = 1:4
    hDwV(r) = quiver3(ax3v, armTipsV(1, r), armTipsV(2, r), 2.0, 0, 0, -1.0, 0, ...
        Color=pal.sky, LineWidth=2.6, MaxHeadSize=0.55);
end

hCutPopV = text(ax3v, 0.50, 0.93, "9.90 V CUTOFF! 78.6% Charge Stranded", ...
    Units="normalized", FontName="Segoe UI", FontWeight="bold", FontSize=10.5, ...
    Color="w", HorizontalAlignment="center", BackgroundColor=pal.vermillion, ...
    EdgeColor=pal.black, LineWidth=1.0, Margin=4, Visible="off");

xlim(ax3v, [-1.75, 1.75]);
ylim(ax3v, [-1.75, 1.75]);
zlim(ax3v, [0, 8.2]);
zlabel(ax3v, "Height [m]", FontName="Segoe UI", FontWeight="bold", FontSize=9.5);
view(ax3v, [-32, 17]);

% Bottom High-Contrast Plot: Live V_term(t) vs 9.90 V Cutoff with Direct Curve Labels
axPv = axes(figV, Position=ly.axplot_pos, Color="w");
hold(axPv, "on");
grid(axPv, "on");
axPv.GridAlpha = 0.22;

pulseMin = [30, 50; 210, 230; 390, 410]/60;
for pIdx = 1:3
    patch([pulseMin(pIdx, 1), pulseMin(pIdx, 2), pulseMin(pIdx, 2), pulseMin(pIdx, 1)], ...
        [9.50, 9.50, 12.15, 12.15], [1.0, 0.93, 0.84], Parent=axPv, ...
        EdgeColor="none", FaceAlpha=0.65);
end
yline(axPv, data.bp.V_cutoff_pack, "--", Color=pal.vermillion, LineWidth=1.8);
text(axPv, 0.12, 9.69, "9.90 V Safety Cutoff", FontName="Segoe UI", FontWeight="bold", ...
    FontSize=8.6, Color=pal.vermillion);

hVR0 = plot(axPv, NaN, NaN, "--", Color=pal.blue, LineWidth=2.4);
hVRC = plot(axPv, NaN, NaN, "-", Color=pal.vermillion, LineWidth=3.0);
hDotV = plot(axPv, 0, data.V_rc(1), "o", MarkerSize=9, ...
    MarkerFaceColor=pal.vermillion, MarkerEdgeColor="w", LineWidth=1.6);

% Direct end-of-curve labels with short pointer stems (zero curve overlap)
hStemR0 = plot(axPv, [5.30, 5.30], [10.52, 10.18], "-", Color=pal.blue, ...
    LineWidth=1.2, Visible="off");
hLblEndR0 = text(axPv, 5.30, 10.65, "Ideal R0 (6.5 min)", FontName="Segoe UI", ...
    FontWeight="bold", FontSize=8.6, Color=pal.blue, HorizontalAlignment="center", ...
    BackgroundColor="w", Margin=1.5, Visible="off");
hStemRC = plot(axPv, [3.50, 3.55], [9.90, 9.75], "-", Color=pal.vermillion, ...
    LineWidth=1.2, Visible="off");
hLblEndRC = text(axPv, 3.55, 9.69, "Real 1-RC (3.5 min)", FontName="Segoe UI", ...
    FontWeight="bold", FontSize=8.6, Color=pal.vermillion, HorizontalAlignment="left", ...
    BackgroundColor="w", Margin=1.5, Visible="off");

xlabel(axPv, "Flight Time [min]", FontName="Segoe UI", FontWeight="bold", FontSize=9.5);
ylabel(axPv, "Battery [V]", FontName="Segoe UI", FontWeight="bold", FontSize=9.5);
xlim(axPv, [0, 6.85]);
ylim(axPv, [9.52, 12.12]);
set(axPv, FontName="Segoe UI", FontSize=9, Box="on", LineWidth=1.0);

% Subtle safe-zone live status bar
hBadgeV = annotation(figV, "textbox", ly.badge_box, ...
    String="", Interpreter="none", FontName="Consolas", FontWeight="bold", ...
    FontSize=8.8, Color=pal.black, HorizontalAlignment="center", ...
    VerticalAlignment="middle", BackgroundColor=[0.95, 0.96, 0.98], ...
    EdgeColor=[0.78, 0.80, 0.84], LineWidth=0.8);

% Render 9:16 1080x1920 MP4
vwV = VideoWriter(mp4Vert, "MPEG-4");
vwV.FrameRate = data.fps;
vwV.Quality = 95;
open(vwV);

fprintf("Rendering 9:16 Reels/TikTok video (%d frames, 1080x1920) to:\n  %s\n", ...
    data.numFrames, mp4Vert);

try
    for k = 1:data.numFrames
        ts = data.tSimAnim(k);
        vc = data.vcAnim(k);
        vrc = data.V_rc(k);
        tPack = data.T_rc(k);
        pElec = data.P_elec(k);
        zk = data.zVis(k);
        isCut = data.isCutoffHold(k);

        % Update 3 KPI Cards
        hKpi(1).String = sprintf("CLIMB\n%.1f m/s", vc);
        hKpi(1).BackgroundColor = ternaryVal(vc > 0.5, [1.0, 0.94, 0.84], [0.965, 0.972, 0.985]);

        hKpi(2).String = sprintf("PACK VOLTAGE\n%.2f V", vrc);
        hKpi(2).BackgroundColor = ternaryVal(isCut, [1.0, 0.88, 0.86], [0.965, 0.972, 0.985]);

        thermCol = thermalColor(tPack, data.T_min, data.T_max);
        hKpi(3).String = sprintf("PACK TEMP\n%.1f %cC", tPack, 176);
        hKpi(3).EdgeColor = thermCol;

        % Update 3D drone + glowing thermal pack + downwash
        zCoM = zk + skidH;
        droneTfV.Matrix = makehgtform("translate", [0, 0, zCoM]);
        spinBase = 18.0*data.tAnim(k) + 6.0*(vc > 0.5)*data.tAnim(k);
        for r = 1:4
            dirSign = 1 - 2*mod(r, 2);
            rotorTfsV(r).Matrix = makehgtform("zrotate", dirSign*spinBase + r*pi/4);
        end
        set(hBattV, FaceColor=thermCol);
        set(hGlowV, FaceColor=thermCol, FaceAlpha=0.25 + 0.20*((tPack - data.T_min)/max(1, data.T_max - data.T_min)));
        shScale = 1.0 + 0.04*zk;
        set(hShV, XData=0.72*shScale*cos(shAng), YData=0.72*shScale*sin(shAng));
        set(hDropV, ZData=[0.015, zCoM]);

        pNorm = min(max((pElec - 75.0)/35.0, 0.25), 1.25);
        dwLen = 0.85 + 1.15*pNorm;
        dwCol = (1 - min(pNorm, 1)*0.65)*pal.sky + min(pNorm, 1)*0.65*pal.blue;
        for r = 1:4
            set(hDwV(r), XData=armTipsV(1, r), YData=armTipsV(2, r), ZData=zCoM - 0.02, ...
                UData=0, VData=0, WData=-dwLen, Color=dwCol, LineWidth=2.0 + 1.6*pNorm);
        end

        % Update bottom voltage curve + direct labels
        mRC = data.simRC.t_s <= ts + 1e-6;
        mR0 = data.simR0.t_s <= data.tSimR0Reveal(k) + 1e-6;
        set(hVRC, XData=data.simRC.t_min(mRC), YData=data.simRC.V_term(mRC));
        set(hVR0, XData=data.simR0.t_min(mR0), YData=data.simR0.V_term(mR0));
        set(hDotV, XData=ts/60, YData=vrc);

        hLblEndRC.Visible = ternaryOnOff(isCut);
        hStemRC.Visible = ternaryOnOff(isCut);
        showR0Lbl = data.tSimR0Reveal(k) >= 340;
        hLblEndR0.Visible = ternaryOnOff(showR0Lbl);
        hStemR0.Visible = ternaryOnOff(showR0Lbl);
        hCutPopV.Visible = ternaryOnOff(isCut && (mod(floor(data.tAnim(k)*6), 2) == 0 || k >= 285));

        hBadgeV.String = sprintf("t = %.2f min  |  SoC = %.1f%%  |  Joule Heat = %.1f W", ...
            ts/60, 100*data.SoC_rc(k), data.P_joule(k));

        drawnow;
        frV = getframe(figV);
        rgbV = frV.cdata;
        if size(rgbV, 1) ~= 1920 || size(rgbV, 2) ~= 1080
            rgbV = imresize(rgbV, [1920, 1080], "lanczos3");
        end
        writeVideo(vwV, rgbV);

        % Export high-contrast cover image on final reveal frame (k = 295)
        if k == 295
            imwrite(rgbV, coverPng);
        end
    end
catch ME
    close(vwV);
    rethrow(ME);
end
close(vwV);

figure(figV);
drawnow;

mp4VInfo = dir(mp4Vert);
covInfo = dir(coverPng);
fprintf("9:16 Export complete:\n  MP4:   %s (%.2f MB, 1080x1920)\n  Cover: %s (%.2f MB)\n", ...
    mp4Vert, mp4VInfo.bytes/1e6, coverPng, covInfo.bytes/1e6);
end

%% ========================================================================
%  SHARED 3D THERMAL QUADCOPTER GEOMETRY & UTILITIES
%  ========================================================================
function [droneTf, rotorTfs, hBattPatch, hBattGlow, armTips] = buildThermalQuadcopter( ...
    ax, colChassis, colFront, colRear, colNose, colDark, skidH)
%BUILDTHERMALQUADCOPTER Build hgtransform X-frame with underside thermal LiPo pack.
droneTf = hgtransform(Parent=ax);

% Central chassis box
hx = 0.25;
hy = 0.17;
hzBot = -0.04;
hzTop = 0.08;
verts = [ ...
    -hx, -hy, hzBot;  hx, -hy, hzBot;  hx,  hy, hzBot; -hx,  hy, hzBot; ...
    -hx*0.88, -hy*0.88, hzTop; hx*0.88, -hy*0.88, hzTop; ...
     hx*0.88,  hy*0.88, hzTop; -hx*0.88,  hy*0.88, hzTop];
faces = [1,2,3,4; 5,6,7,8; 1,2,6,5; 2,3,7,6; 3,4,8,7; 4,1,5,8];
patch(Parent=droneTf, Faces=faces, Vertices=verts, ...
    FaceColor=colChassis, EdgeColor=colDark, LineWidth=0.9, ...
    FaceLighting="gouraud", SpecularStrength=0.35, HandleVisibility="off");

% Underside color-coded thermal LiPo battery pack + translucent thermal glow halo
bx = 0.23;
by = 0.14;
bz1 = -0.17;
bz2 = -0.045;
bVerts = [ ...
    -bx, -by, bz1;  bx, -by, bz1;  bx,  by, bz1; -bx,  by, bz1; ...
    -bx, -by, bz2;  bx, -by, bz2;  bx,  by, bz2; -bx,  by, bz2];
hBattPatch = patch(Parent=droneTf, Faces=faces, Vertices=bVerts, ...
    FaceColor=[0.10, 0.55, 0.88], EdgeColor=colDark, LineWidth=1.0, ...
    FaceLighting="gouraud", SpecularStrength=0.5, HandleVisibility="off");

gx = 0.29;
gy = 0.19;
gVerts = [ ...
    -gx, -gy, bz1 - 0.03;  gx, -gy, bz1 - 0.03;  gx,  gy, bz1 - 0.03; -gx,  gy, bz1 - 0.03; ...
    -gx, -gy, bz2 + 0.02;  gx, -gy, bz2 + 0.02;  gx,  gy, bz2 + 0.02; -gx,  gy, bz2 + 0.02];
hBattGlow = patch(Parent=droneTf, Faces=faces, Vertices=gVerts, ...
    FaceColor=[0.10, 0.55, 0.88], FaceAlpha=0.22, EdgeColor="none", ...
    FaceLighting="none", HandleVisibility="off");

% Bright front-nose chevron
chevVerts = [0.12,-0.10,hzTop+0.008; 0.38,0.00,hzTop+0.008; ...
             0.12,0.10,hzTop+0.008; 0.19,0.00,hzTop+0.008];
patch(Parent=droneTf, Faces=[1,2,4; 4,2,3], Vertices=chevVerts, ...
    FaceColor=colNose, EdgeColor="w", LineWidth=0.8, ...
    FaceLighting="none", HandleVisibility="off");

% Landing skids
skidY = 0.26;
skidX = 0.34;
for sgn = [-1, 1]
    yRail = sgn*skidY;
    addTube(droneTf, [-skidX, yRail, -skidH], [skidX, yRail, -skidH], 0.018, colDark);
    addTube(droneTf, [ 0.14, sgn*0.12, hzBot], [ 0.18, yRail, -skidH], 0.016, colDark);
    addTube(droneTf, [-0.14, sgn*0.12, hzBot], [-0.18, yRail, -skidH], 0.016, colDark);
end

% 4 cylindrical arms, motor bells, and translucent spinning rotors
armLen = 0.78;
rotorRad = 0.34;
armAngDeg = [45, -45, 135, -135];
bellColors = {colFront, colFront, colRear, colRear};
discAng = linspace(0, 2*pi, 44);
[cxBell, cyBell, czBell] = cylinder(0.068, 18);
czBell = 0.105*czBell - 0.015;

armTips = zeros(2, 4);
rotorTfs = gobjects(1, 4);
for r = 1:4
    tipX = armLen*cosd(armAngDeg(r));
    tipY = armLen*sind(armAngDeg(r));
    armTips(:, r) = [tipX; tipY];

    addTube(droneTf, [0, 0, 0.01], [tipX, tipY, 0.01], 0.028, colChassis);
    surf(cxBell + tipX, cyBell + tipY, czBell, Parent=droneTf, ...
        FaceColor=bellColors{r}, EdgeColor="none", FaceLighting="gouraud", ...
        SpecularStrength=0.65, HandleVisibility="off");

    zDisc = 0.115;
    patch(rotorRad*cos(discAng) + tipX, rotorRad*sin(discAng) + tipY, ...
        zDisc*ones(size(discAng)), bellColors{r}, Parent=droneTf, ...
        FaceAlpha=0.25, EdgeColor=bellColors{r}, LineWidth=1.5, ...
        FaceLighting="none", HandleVisibility="off");

    hubTf = hgtransform(Parent=droneTf, ...
        Matrix=makehgtform("translate", [tipX, tipY, zDisc + 0.006]));
    rotorTfs(r) = hgtransform(Parent=hubTf);
    bL = rotorRad*0.92;
    bW = 0.032;
    bladeX = [-bL, -0.05, 0.05, bL, bL, 0.05, -0.05, -bL];
    bladeY = [-bW, -bW*0.6, -bW*0.6, -bW, bW, bW*0.6, bW*0.6, bW];
    patch(Parent=rotorTfs(r), XData=bladeX, YData=bladeY, ...
        ZData=zeros(size(bladeX)), FaceColor=colDark, FaceAlpha=0.75, ...
        EdgeColor="none", FaceLighting="none", HandleVisibility="off");
end
end

function addTube(parentTf, p1, p2, radius, colorRgb)
%ADDTUBE Draw a shaded cylindrical tube between p1 and p2.
vec = p2 - p1;
len = norm(vec);
if len < 1e-9
    return;
end
u = vec/len;
[cx, cy, cz] = cylinder(radius, 12);
cz = cz*len;
if abs(u(3)) < 0.99
    ref = [0, 0, 1];
else
    ref = [1, 0, 0];
end
e1 = cross(ref, u);
e1 = e1/norm(e1);
e2 = cross(u, e1);
R = [e1(:), e2(:), u(:)];
ptsTop = R*[cx(1, :); cy(1, :); cz(1, :)] + p1(:);
ptsBot = R*[cx(2, :); cy(2, :); cz(2, :)] + p1(:);
surf([ptsTop(1, :); ptsBot(1, :)], [ptsTop(2, :); ptsBot(2, :)], ...
    [ptsTop(3, :); ptsBot(3, :)], Parent=parentTf, FaceColor=colorRgb, ...
    EdgeColor="none", FaceLighting="gouraud", SpecularStrength=0.45, ...
    HandleVisibility="off");
end

function rgb = thermalColor(tempC, tMin, tMax)
%THERMALCOLOR Map pack temperature smoothly from cool blue (25C) to warm amber (33.5C).
u = min(max((tempC - tMin)/max(0.5, tMax - tMin), 0.0), 1.0);
coolBlue = [0.08, 0.52, 0.86];
midTeal  = [0.18, 0.72, 0.62];
warmAmb  = [0.95, 0.48, 0.04];
if u < 0.5
    w = 2*u;
    rgb = (1 - w)*coolBlue + w*midTeal;
else
    w = 2*(u - 0.5);
    rgb = (1 - w)*midTeal + w*warmAmb;
end
end

function val = ternaryOnOff(cond)
%TERNARYONOFF Return "on" or "off" string for Visible properties.
if cond
    val = "on";
else
    val = "off";
end
end

function out = ternaryVal(cond, a, b)
%TERNARYVAL Return a if cond is true, else b.
if cond
    out = a;
else
    out = b;
end
end
