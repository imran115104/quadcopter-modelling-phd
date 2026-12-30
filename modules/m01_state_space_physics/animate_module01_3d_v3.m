%% Module 01 (v3): Publication-Grade 3D Quadcopter Digital Twin & Poster Plate
% Renders a 10-second, 30 fps, 1080p synchronized 3D ENU/FLU quadcopter
% animation and a dedicated 16x9-inch, 300 DPI poster-ready plate (+2 pt
% typography) using +drone/params.m and +drone/vertical_rhs.m:
%   - figures/m01_live_3d_demo_v3.mp4 (MPEG-4, 30 fps, 1920x1080, 10.0 s)
%   - figures/m01_poster_plate.png    (Dedicated 16x9 in canvas, 300 DPI)

%% 1. Environment, Paths & Okabe-Ito Colorblind-Safe Palette
scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end

figDir = fullfile(scriptDir, "figures");
if ~exist(figDir, "dir")
    mkdir(figDir);
end

mp4Path = fullfile(figDir, "m01_live_3d_demo_v3.mp4");
posterPath = fullfile(figDir, "m01_poster_plate.png");

pal = struct( ...
    "blue",       [0.000, 0.447, 0.698], ... % #0072B2 Total Thrust T / Std 0.75 kg
    "green",      [0.000, 0.620, 0.451], ... % #009E73 Vertical T_z / Controllability
    "orange",     [0.902, 0.624, 0.000], ... % #E69F00 Lateral T_x / Thermal 0.90 kg / Tilt
    "vermillion", [0.835, 0.369, 0.000], ... % #D55E00 Weight W / Total Delta a_z / Nose
    "sky",        [0.337, 0.706, 0.914], ... % #56B4E9 Rear Rotors / Coupled Ghost Drift
    "purple",     [0.800, 0.475, 0.655], ... % #CC79A7 Downdraft d_z / Gust loss
    "charcoal",   [0.160, 0.180, 0.210], ...
    "black",      [0.080, 0.080, 0.080], ...
    "grey",       [0.560, 0.560, 0.560]);

%% 2. Simulate 10-Second Vertical Physics + Coupled 2D Ghost Drift (RK4)
pStd = drone.params("standard");
pThm = drone.params("thermal");

fps = 30;
durationSec = 10.0;
numFrames = round(fps*durationSec);
dt = 1/fps;
tVec = (0:(numFrames - 1))*dt;

zHist = zeros(1, numFrames);
vzHist = zeros(1, numFrames);
azHist = zeros(1, numFrames);
dAzTotalHist = zeros(1, numFrames);
dAzTiltHist = zeros(1, numFrames);
dAzGustHist = zeros(1, numFrames);
xGhostHist = zeros(1, numFrames);
THist = zeros(1, numFrames);
dzHist = zeros(1, numFrames);
thetaHist = zeros(1, numFrames);
phiHist = zeros(1, numFrames);
detNormHist = zeros(1, numFrames);
resStdHist = zeros(1, numFrames);
resThmHist = zeros(1, numFrames);
R_BI_hist = zeros(3, 3, numFrames);
phaseNameHist = strings(1, numFrames);

xVert = [0.0; 0.0];  % Active 1D vertical state [z; v_z]
xHoriz = [0.0; 0.0]; % Coupled 2D ghost drift state [x_2D; v_x]

for k = 1:numFrames
    tk = tVec(k);
    [Tk, dzk, phik, thetak, psik, pName] = flightProfileV3(tk);
    [xdotk, ~, auxk] = drone.vertical_rhs(xVert, Tk, dzk, pStd, ...
        phi=phik, theta=thetak, psi=psik);

    zHist(k) = xVert(1);
    vzHist(k) = xVert(2);
    azHist(k) = xdotk(2);
    azIdeal = Tk/pStd.m - pStd.g;
    dAzTiltHist(k) = Tk*(cos(phik)*cos(thetak) - 1)/pStd.m;
    dAzGustHist(k) = dzk/pStd.m;
    dAzTotalHist(k) = azHist(k) - azIdeal;

    xGhostHist(k) = xHoriz(1);
    THist(k) = Tk;
    dzHist(k) = dzk;
    thetaHist(k) = thetak;
    phiHist(k) = phik;
    detNormHist(k) = (cos(phik)*cos(thetak))^2;
    resStdHist(k) = pStd.T_max*cos(phik)*cos(thetak) - pStd.W;
    resThmHist(k) = pThm.T_max*cos(phik)*cos(thetak) - pThm.W;
    R_BI_hist(:, :, k) = auxk.R_BI;
    phaseNameHist(k) = pName;

    if k < numFrames
        [T1, dz1, phi1, th1, psi1] = flightProfileV3(tk);
        [T2, dz2, phi2, th2, psi2] = flightProfileV3(tk + 0.5*dt);
        [T4, dz4, phi4, th4, psi4] = flightProfileV3(tk + dt);

        k1v = drone.vertical_rhs(xVert, T1, dz1, pStd, phi=phi1, theta=th1, psi=psi1);
        k2v = drone.vertical_rhs(xVert + 0.5*dt*k1v, T2, dz2, pStd, phi=phi2, theta=th2, psi=psi2);
        k3v = drone.vertical_rhs(xVert + 0.5*dt*k2v, T2, dz2, pStd, phi=phi2, theta=th2, psi=psi2);
        k4v = drone.vertical_rhs(xVert + dt*k3v, T4, dz4, pStd, phi=phi4, theta=th4, psi=psi4);
        xVert = xVert + (dt/6)*(k1v + 2*k2v + 2*k3v + k4v);
        xVert(1) = max(0, xVert(1));

        k1h = horizGhostRhs(xHoriz, T1, th1, pStd);
        k2h = horizGhostRhs(xHoriz + 0.5*dt*k1h, T2, th2, pStd);
        k3h = horizGhostRhs(xHoriz + 0.5*dt*k2h, T2, th2, pStd);
        k4h = horizGhostRhs(xHoriz + dt*k3h, T4, th4, pStd);
        xHoriz = xHoriz + (dt/6)*(k1h + 2*k2h + 2*k3h + k4h);
    end
end

thetaDegGrid = linspace(0, 70, 280);
resStdNominal = pStd.T_max.*cosd(thetaDegGrid) - pStd.W;
resThmNominal = pThm.T_max.*cosd(thetaDegGrid) - pThm.W;
ghostScale = 2.6/max(1.0, max(xGhostHist));

simData = struct( ...
    "tVec", tVec, ...
    "zHist", zHist, ...
    "vzHist", vzHist, ...
    "azHist", azHist, ...
    "dAzTotalHist", dAzTotalHist, ...
    "dAzTiltHist", dAzTiltHist, ...
    "dAzGustHist", dAzGustHist, ...
    "xGhostHist", xGhostHist, ...
    "xGhostVis", ghostScale*xGhostHist, ...
    "THist", THist, ...
    "dzHist", dzHist, ...
    "thetaHist", thetaHist, ...
    "detNormHist", detNormHist, ...
    "resStdHist", resStdHist, ...
    "resThmHist", resThmHist, ...
    "thetaDegGrid", thetaDegGrid, ...
    "resStdNominal", resStdNominal, ...
    "resThmNominal", resThmNominal, ...
    "R_BI_hist", R_BI_hist, ...
    "phaseNameHist", phaseNameHist, ...
    "pStd", pStd, ...
    "pThm", pThm, ...
    "skidClearance", 0.24, ...
    "fScale", 0.25, ...
    "shAng", linspace(0, 2*pi, 64));

fprintf("v3 simulation ready: z in [%.2f, %.2f] m, coupled drift x_2D(10s) = %.1f m, min Delta a_z = %.2f m/s^2.\n", ...
    min(zHist), max(zHist), xGhostHist(end), min(dAzTotalHist));

%% 3. Build Live Video Dashboard & Export 1080p MP4 (30 fps, 10 s)
[figLive, gfxLive] = createDashboardFigure(simData, pal, false);

vw = VideoWriter(mp4Path, "MPEG-4");
vw.FrameRate = fps;
vw.Quality = 95;
open(vw);

fprintf("Rendering %d frames at 1080p (%d fps) to:\n  %s\n", numFrames, fps, mp4Path);

try
    for k = 1:numFrames
        updateDashboardFrame(k, simData, gfxLive, false);
        drawnow;

        fr = getframe(figLive);
        rgb1080 = fr.cdata;
        if size(rgb1080, 1) ~= 1080 || size(rgb1080, 2) ~= 1920
            rgb1080 = imresize(rgb1080, [1080, 1920], "lanczos3");
        end
        writeVideo(vw, rgb1080);
    end
catch ME
    close(vw);
    rethrow(ME);
end

close(vw);

% Set live interactive window to the hero pitch frame (t = 4.60 s)
heroIdx = 139;
updateDashboardFrame(heroIdx, simData, gfxLive, true);
drawnow;

%% 4. Dedicated Poster-Ready Export (16x9 in Canvas, +2 pt Typography, 300 DPI)
[figPoster, gfxPoster] = createDashboardFigure(simData, pal, true);
updateDashboardFrame(heroIdx, simData, gfxPoster, true);
drawnow;

exportgraphics(figPoster, posterPath, Resolution=300);
close(figPoster);

% Bring live video dashboard window cleanly to the front
figure(figLive);
drawnow;

mp4Info = dir(mp4Path);
posterInfo = dir(posterPath);
fprintf("Export complete (live figure kept open in foreground):\n");
fprintf("  MP4:          %s (%.2f MB, 1920x1080, %d fps, %.1f s)\n", ...
    mp4Path, mp4Info.bytes/1e6, fps, durationSec);
fprintf("  Poster Plate: %s (%.2f MB, dedicated 16x9 in @ 300 DPI, +2 pt font)\n", ...
    posterPath, posterInfo.bytes/1e6);

%% Local Helper Functions
function [fig, gfx] = createDashboardFigure(s, pal, isPoster)
%CREATEDASHBOARDFIGURE Construct either the live 1080p figure or 16x9 poster plate.
if isPoster
    fsBump = 2.0;
    fig = figure( ...
        Visible="off", ...
        Color="w", ...
        Units="inches", ...
        Position=[0.4, 0.4, 16.0, 9.0]);
else
    fsBump = 0.0;
    scr = get(groot, "ScreenSize");
    winW = min(1600, round(0.88*scr(3)));
    winH = round(winW*9/16);
    if winH > round(0.86*scr(4))
        winH = round(0.86*scr(4));
        winW = round(winH*16/9);
    end
    winX = max(20, round((scr(3) - winW)/2));
    winY = max(40, round((scr(4) - winH)/2));
    fig = figure( ...
        Name="Module 01 (v3) - Live 3D Quadcopter Digital Twin", ...
        Color="w", ...
        Units="pixels", ...
        Position=[winX, winY, winW, winH]);
end

% Typography scale (poster bumps all font sizes by +2 pt)
fsEq = 11.5 + fsBump;
fsTitle = 10.2 + fsBump;
fsAxis = 9.4 + fsBump;
fsTick = 8.8 + fsBump;
fsLegend = 7.8 + fsBump;
fsAnnot = 8.1 + fsBump;
fsFooter = 8.6 + fsBump;

% Reserve bottom 6.6% exclusively for monospaced footer & top margin for 1-line sgtitle
tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact", ...
    OuterPosition=[0.010, 0.068, 0.966, 0.880]);

% Single clean LaTeX equation line via sgtitle
sgHandle = sgtitle(fig, ...
    "$m\ddot{z} = T\cos\theta + d_z - mg$", ...
    Interpreter="latex", FontSize=fsEq, Color=pal.black);

% Crisp monospaced footer bar with explicit SI units (zero horizontal jitter)
hFooter = annotation(fig, "textbox", [0.014, 0.009, 0.972, 0.048], ...
    String="Initializing telemetry...", ...
    Interpreter="none", FontName="Consolas", FontSize=fsFooter, Color=pal.black, ...
    HorizontalAlignment="center", VerticalAlignment="middle", ...
    BackgroundColor=[0.955, 0.965, 0.980], EdgeColor=[0.70, 0.75, 0.82], ...
    LineWidth=0.9, Margin=2);

%% Tile 1 (Left, [2 1] span): 3D hgtransform Quadcopter + Ghost Drift
ax3d = nexttile(tl, 1, [2, 1]);
hold(ax3d, "on");
grid(ax3d, "on");
ax3d.GridAlpha = 0.22;
set(ax3d, Color="w", TickLabelInterpreter="latex", FontSize=fsTick, Box="on");

% Ground launch pad at z = 0
padAng = linspace(0, 2*pi, 96);
patch(1.32*cos(padAng), 1.32*sin(padAng), zeros(size(padAng)), ...
    [0.95, 0.96, 0.97], Parent=ax3d, EdgeColor=[0.72, 0.74, 0.76], ...
    LineWidth=1.1, FaceLighting="none", HandleVisibility="off");
plot3(ax3d, 0.74*cos(padAng), 0.74*sin(padAng), 0.008*ones(size(padAng)), ...
    "--", Color=[0.72, 0.74, 0.76], LineWidth=0.9, HandleVisibility="off");
plot3(ax3d, [-1.2, 3.0], [0, 0], [0.008, 0.008], ":", Color=pal.grey, HandleVisibility="off");
plot3(ax3d, [0, 0], [-1.2, 1.2], [0.008, 0.008], ":", Color=pal.grey, HandleVisibility="off");
text(ax3d, 2.75, -0.35, 0.16, "$+X_{\mathcal{I}}$ (Fwd)", Interpreter="latex", ...
    FontSize=fsAnnot, Color=pal.black, HorizontalAlignment="center");

% Dynamic soft grey shadow ellipse & vertical slice guide
hShadow = patch(0.75*cos(s.shAng), 0.75*sin(s.shAng), 0.015*ones(size(s.shAng)), ...
    [0.45, 0.48, 0.52], Parent=ax3d, FaceAlpha=0.35, EdgeColor="none", ...
    FaceLighting="none", HandleVisibility="off");
plot3(ax3d, [0, 0], [0, 0], [0.015, 9.4], ":", Color=[0.78, 0.81, 0.85], ...
    LineWidth=1.0, HandleVisibility="off");
hDropLine = plot3(ax3d, [0, 0], [0, 0], [0.015, s.skidClearance], "--", Color=pal.grey, ...
    LineWidth=1.35, HandleVisibility="off");

% Leader-line callout for active 1D vertical-slice constraint
plot3(ax3d, [-1.05, 0], [0.85, 0], [9.15, 8.80], "-", Color=pal.grey, ...
    LineWidth=0.85, HandleVisibility="off");
plot3(ax3d, 0, 0, 8.80, "o", MarkerSize=4.5, MarkerFaceColor=pal.grey, ...
    MarkerEdgeColor="none", HandleVisibility="off");
text(ax3d, -1.08, 0.90, 9.20, "1D vertical slice ($x \equiv 0$)", ...
    Interpreter="latex", FontSize=fsAnnot, Color=pal.black, ...
    HorizontalAlignment="right", BackgroundColor="w", EdgeColor=pal.grey, ...
    LineWidth=0.6, Margin=2);

% Faint coupled horizontal ghost drift preview + animated trail + leader callout
plot3(ax3d, s.xGhostVis, zeros(size(s.xGhostVis)), s.zHist + s.skidClearance, ":", ...
    Color=[0.76, 0.86, 0.94], LineWidth=1.0, HandleVisibility="off");
hGhostTrail = plot3(ax3d, NaN, NaN, NaN, "--", Color=pal.sky, LineWidth=1.8, ...
    DisplayName="Coupled Ghost Drift $x_{\mathrm{2D}}(t)$");
hGhostTether = plot3(ax3d, [0, 0], [0, 0], [0, 0], ":", Color=pal.sky, ...
    LineWidth=1.3, HandleVisibility="off");
hGhostMarker = plot3(ax3d, NaN, NaN, NaN, "o", MarkerSize=7.5, ...
    MarkerFaceColor=[0.80, 0.91, 0.98], MarkerEdgeColor=pal.sky, LineWidth=1.4, ...
    HandleVisibility="off");
hGhostLeader = plot3(ax3d, [0, 0], [0, 0], [0, 0], "-", Color=pal.blue, ...
    LineWidth=0.8, HandleVisibility="off", Visible="off");
hGhostLbl = text(ax3d, 0, 0, 0, "", Interpreter="latex", FontSize=fsAnnot, ...
    Color=pal.blue, BackgroundColor="w", EdgeColor=pal.sky, LineWidth=0.6, ...
    Margin=2, Visible="off");

% Single hgtransform 3D X-frame quadcopter + lighting
[droneTf, rotorTfs] = buildQuadcopterAssembly(ax3d, pal.charcoal, pal.orange, ...
    pal.sky, pal.vermillion, pal.black, s.skidClearance);
lighting(ax3d, "gouraud");
camlight(ax3d, "headlight");
light(ax3d, Position=[6, -5, 14], Style="local", Color=[0.72, 0.72, 0.75]);

% Live quiver3 force vectors (strict physical scale)
hQuivT = quiver3(ax3d, 0, 0, 0, 0, 0, 1, 0, Color=pal.blue, LineWidth=2.9, ...
    MaxHeadSize=0.45, DisplayName="Total Thrust $\mathbf{T}$");
hQuivTz = quiver3(ax3d, 0, 0, 0, 0, 0, 1, 0, Color=pal.green, LineWidth=2.6, ...
    MaxHeadSize=0.45, DisplayName="Vertical $T_z$");
hQuivTx = quiver3(ax3d, 0, 0, 0, 0, 0, 0, 0, Color=pal.orange, LineWidth=2.6, ...
    MaxHeadSize=0.50, DisplayName="Lateral $T_x$");
hQuivW = quiver3(ax3d, 0, 0, 0, 0, 0, -1, 0, Color=pal.vermillion, LineWidth=2.6, ...
    MaxHeadSize=0.45, DisplayName="Weight $W$");
hQuivDz = quiver3(ax3d, 0, 0, 0, 0, 0, 0, 0, Color=pal.purple, LineWidth=2.8, ...
    MaxHeadSize=0.60, DisplayName="Downdraft $d_z$ ($3\times$)");

hGuideTop = plot3(ax3d, [0, 0], [0, 0], [0, 0], ":", Color=pal.green, ...
    LineWidth=1.25, HandleVisibility="off");
hGuideSide = plot3(ax3d, [0, 0], [0, 0], [0, 0], ":", Color=pal.orange, ...
    LineWidth=1.25, HandleVisibility="off");

% Compact bordered tip labels
hLblT = text(ax3d, 0, 0, 0, "$\mathbf{T}$", Interpreter="latex", FontSize=fsAnnot + 0.5, ...
    Color=pal.blue, BackgroundColor="w", EdgeColor=pal.blue, LineWidth=0.5, Margin=1);
hLblTz = text(ax3d, 0, 0, 0, "$T_z$", Interpreter="latex", FontSize=fsAnnot, ...
    Color=pal.green, BackgroundColor="w", EdgeColor=pal.green, LineWidth=0.5, Margin=1);
hLblTx = text(ax3d, 0, 0, 0, "$T_x$", Interpreter="latex", FontSize=fsAnnot, ...
    Color=pal.orange, BackgroundColor="w", EdgeColor=pal.orange, LineWidth=0.5, ...
    Margin=1, Visible="off");
hLblW = text(ax3d, 0, 0, 0, "$W$", Interpreter="latex", FontSize=fsAnnot, ...
    Color=pal.vermillion, BackgroundColor="w", EdgeColor=pal.vermillion, LineWidth=0.5, Margin=1);
hLblDz = text(ax3d, 0, 0, 0, "$d_z$", Interpreter="latex", FontSize=fsAnnot, ...
    Color=pal.purple, BackgroundColor="w", EdgeColor=pal.purple, LineWidth=0.5, ...
    Margin=1, Visible="off");

xlabel(ax3d, "$X_{\mathcal{I}}$ (East / Fwd) $[\mathrm{m}]$", Interpreter="latex", FontSize=fsAxis);
ylabel(ax3d, "$Y_{\mathcal{I}}$ (North / Left) $[\mathrm{m}]$", Interpreter="latex", FontSize=fsAxis);
zlabel(ax3d, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=fsAxis);
title(ax3d, "(a) 3D Quadcopter (ENU/FLU), Force Vectors \& Coupled Drift", ...
    Interpreter="latex", FontSize=fsTitle);

xlim(ax3d, [-1.9, 3.4]);
ylim(ax3d, [-2.2, 2.2]);
zlim(ax3d, [0, 9.8]);
xticks(ax3d, [-1, 0, 1, 2, 3]);
yticks(ax3d, [-1, 0, 1, 2]);
view(ax3d, [-32, 20]);

% Outer legend below Tile 1 (outside plot box)
lgd3d = legend(ax3d, Orientation="horizontal", NumColumns=3, ...
    Interpreter="latex", FontSize=fsLegend, Box="on");
lgd3d.Location = "southoutside";

%% Tile 2 (Top-Right): Max Thrust Reserve (T_max*cos(theta) - mg) & Controllability
axRes = nexttile(tl, 2);
detGrid = cosd(s.thetaDegGrid).^2;

yyaxis(axRes, "left");
hold(axRes, "on");
grid(axRes, "on");
axRes.GridAlpha = 0.22;

% Shaded infeasible region T_max*cos(theta) < mg (cleanly below y = 0)
patch([-3, 73, 73, -3], [-4.2, -4.2, 0, 0], [0.985, 0.915, 0.895], ...
    Parent=axRes, EdgeColor="none", FaceAlpha=0.65, HandleVisibility="off");
yline(axRes, 0, "-", Color=pal.black, LineWidth=1.15, HandleVisibility="off");

% Static Max Thrust Reserve curves (0.75 kg & 0.90 kg) + live gust-adjusted dotted curves
pResStd = plot(axRes, s.thetaDegGrid, s.resStdNominal, "-", Color=pal.blue, LineWidth=2.2);
pResThm = plot(axRes, s.thetaDegGrid, s.resThmNominal, "-", Color=pal.orange, LineWidth=2.2);
hResStdDyn = plot(axRes, s.thetaDegGrid, s.resStdNominal, ":", Color=pal.blue, LineWidth=1.4);
hResThmDyn = plot(axRes, s.thetaDegGrid, s.resThmNominal, ":", Color=pal.orange, LineWidth=1.4);

% Static ceiling markers with crisp leader-line callouts
plot(axRes, s.pStd.theta_max_deg, 0, "v", MarkerSize=6.5, MarkerFaceColor=pal.blue, ...
    MarkerEdgeColor="w", HandleVisibility="off");
plot(axRes, s.pThm.theta_max_deg, 0, "v", MarkerSize=6.5, MarkerFaceColor=pal.orange, ...
    MarkerEdgeColor="w", HandleVisibility="off");

plot(axRes, [s.pThm.theta_max_deg, 45.0], [0, -1.75], "-", Color=pal.orange, ...
    LineWidth=0.8, HandleVisibility="off");
text(axRes, 44.5, -1.85, "$53.1^\circ$ (0.90 kg)", Interpreter="latex", ...
    FontSize=fsAnnot - 0.3, Color=pal.orange, HorizontalAlignment="right", ...
    BackgroundColor="w", EdgeColor=pal.orange, LineWidth=0.5, Margin=1.5);

plot(axRes, [s.pStd.theta_max_deg, 54.0], [0, -3.15], "-", Color=pal.blue, ...
    LineWidth=0.8, HandleVisibility="off");
text(axRes, 53.5, -3.25, "$60.0^\circ$ (0.75 kg)", Interpreter="latex", ...
    FontSize=fsAnnot - 0.3, Color=pal.blue, HorizontalAlignment="right", ...
    BackgroundColor="w", EdgeColor=pal.blue, LineWidth=0.5, Margin=1.5);

text(axRes, 1.5, -2.55, "Infeasible: $T_{\max}\cos\theta < mg$", ...
    Interpreter="latex", FontSize=fsAnnot, Color=pal.vermillion, ...
    BackgroundColor=[1, 1, 1, 0.80], EdgeColor=pal.vermillion, LineWidth=0.5, Margin=2);

% Live vertical cursor & moving markers
hResVert = plot(axRes, [0, 0], [-4.2, 8.2], "--", Color=pal.grey, LineWidth=1.1, ...
    HandleVisibility="off");
hDotStd = plot(axRes, 0, s.pStd.T_max - s.pStd.W, "o", MarkerSize=8.5, ...
    MarkerFaceColor=pal.blue, MarkerEdgeColor="w", LineWidth=1.4, HandleVisibility="off");
hDotThm = plot(axRes, 0, s.pThm.T_max - s.pThm.W, "s", MarkerSize=8.0, ...
    MarkerFaceColor=pal.orange, MarkerEdgeColor="w", LineWidth=1.3, HandleVisibility="off");

ylabel(axRes, "Max Thrust Reserve $(T_{\max}\cos\theta - mg)\;[\mathrm{N}]$", ...
    Interpreter="latex", FontSize=fsAxis - 0.3);
ylim(axRes, [-4.0, 8.4]);
axRes.YColor = pal.black;

% Right y-axis: aligned so 0 matches 0 N reserve line, ticks strictly in [0, 1]
yyaxis(axRes, "right");
pDet = plot(axRes, s.thetaDegGrid, detGrid, "--", Color=pal.green, LineWidth=1.9);
hDotDet = plot(axRes, 0, 1.0, "d", MarkerSize=7.5, MarkerFaceColor=pal.green, ...
    MarkerEdgeColor="w", LineWidth=1.2, HandleVisibility="off");
ylabel(axRes, "Controllability $\cos^2\phi\cos^2\theta\;[-]$", ...
    Interpreter="latex", FontSize=fsAxis - 0.3);
ylim(axRes, [-4.0/8.4*1.05, 1.05]);
yticks(axRes, [0, 0.25, 0.5, 0.75, 1.0]);
axRes.YColor = pal.green;

yyaxis(axRes, "left");
xlim(axRes, [-2.5, 72.0]);
xlabel(axRes, "Pitch Angle $\theta\;[\mathrm{deg}]$", Interpreter="latex", FontSize=fsAxis);
title(axRes, "(b) Max Thrust Reserve \& Controllability Margin", ...
    Interpreter="latex", FontSize=fsTitle);

% Legend placed cleanly OUTSIDE top of panel (b)
lgdRes = legend(axRes, [pResStd, pResThm, pDet], ...
    {"Std. $0.75\;\mathrm{kg}$", "Thermal $0.90\;\mathrm{kg}$", "$\cos^2\phi\cos^2\theta$"}, ...
    Orientation="horizontal", NumColumns=3, Interpreter="latex", ...
    FontSize=fsLegend, Box="on");
lgdRes.Location = "northoutside";
set(axRes, TickLabelInterpreter="latex", FontSize=fsTick, Box="on");

%% Tile 3 (Bottom-Right): Compact Residual / Discrepancy Trace Delta a_z(t)
axResid = nexttile(tl, 4);
hold(axResid, "on");
grid(axResid, "on");
axResid.GridAlpha = 0.22;

% Subtle phase background bands
patch([0, 2, 2, 0], [-2.40, -2.40, 0.36, 0.36], [0.94, 0.97, 1.00], ...
    Parent=axResid, EdgeColor="none", FaceAlpha=0.55, HandleVisibility="off");
patch([2, 6, 6, 2], [-2.40, -2.40, 0.36, 0.36], [1.00, 0.97, 0.91], ...
    Parent=axResid, EdgeColor="none", FaceAlpha=0.55, HandleVisibility="off");
patch([6, 10, 10, 6], [-2.40, -2.40, 0.36, 0.36], [0.98, 0.94, 0.98], ...
    Parent=axResid, EdgeColor="none", FaceAlpha=0.55, HandleVisibility="off");

yline(axResid, 0, "-", Color=pal.black, LineWidth=1.0, HandleVisibility="off");
text(axResid, 1.0, 0.20, "Phase 1", Interpreter="latex", FontSize=fsAnnot - 0.2, ...
    Color=pal.blue, HorizontalAlignment="center");
text(axResid, 4.0, 0.20, "Phase 2 (Pitch)", Interpreter="latex", FontSize=fsAnnot - 0.2, ...
    Color=pal.orange, HorizontalAlignment="center");
text(axResid, 8.0, 0.20, "Phase 3 (Downdraft)", Interpreter="latex", FontSize=fsAnnot - 0.2, ...
    Color=pal.purple, HorizontalAlignment="center");

% Faint full mission preview curve
plot(axResid, s.tVec, s.dAzTotalHist, ":", Color=[0.74, 0.74, 0.74], LineWidth=1.0, ...
    HandleVisibility="off");

% Animated discrepancy traces
hResTotLine = plot(axResid, NaN, NaN, "-", Color=pal.vermillion, LineWidth=2.4, ...
    DisplayName="Total $\Delta a_z(t)$");
hResTiltLine = plot(axResid, NaN, NaN, "--", Color=pal.orange, LineWidth=1.7, ...
    DisplayName="Tilt $\frac{T}{m}(\cos\theta - 1)$");
hResGustLine = plot(axResid, NaN, NaN, "-.", Color=pal.purple, LineWidth=1.7, ...
    DisplayName="Gust $d_z/m$");
hResNowDot = plot(axResid, s.tVec(1), s.dAzTotalHist(1), "o", MarkerSize=8.5, ...
    MarkerFaceColor=pal.vermillion, MarkerEdgeColor="w", LineWidth=1.4, ...
    HandleVisibility="off");
hResNowLine = plot(axResid, [0, 0], [-2.40, 0.36], ":", Color=pal.grey, ...
    LineWidth=1.0, HandleVisibility="off");

xlabel(axResid, "Time $t\;[\mathrm{s}]$", Interpreter="latex", FontSize=fsAxis);
ylabel(axResid, "Residual $\Delta a_z\;[\mathrm{m/s^2}]$", Interpreter="latex", FontSize=fsAxis);
title(axResid, "(c) Vertical Acceleration Discrepancy Trace $\Delta a_z(t)$", ...
    Interpreter="latex", FontSize=fsTitle);
xlim(axResid, [0, 10.0]);
ylim(axResid, [-2.38, 0.36]);

% Legend placed cleanly OUTSIDE top of panel (c)
lgdResid = legend(axResid, Orientation="horizontal", NumColumns=3, ...
    Interpreter="latex", FontSize=fsLegend, Box="on");
lgdResid.Location = "northoutside";
set(axResid, TickLabelInterpreter="latex", FontSize=fsTick, Box="on");

gfx = struct( ...
    "sgHandle", sgHandle, ...
    "hFooter", hFooter, ...
    "droneTf", droneTf, ...
    "rotorTfs", rotorTfs, ...
    "hShadow", hShadow, ...
    "hDropLine", hDropLine, ...
    "hGhostTrail", hGhostTrail, ...
    "hGhostTether", hGhostTether, ...
    "hGhostMarker", hGhostMarker, ...
    "hGhostLeader", hGhostLeader, ...
    "hGhostLbl", hGhostLbl, ...
    "hQuivT", hQuivT, ...
    "hQuivTz", hQuivTz, ...
    "hQuivTx", hQuivTx, ...
    "hQuivW", hQuivW, ...
    "hQuivDz", hQuivDz, ...
    "hGuideTop", hGuideTop, ...
    "hGuideSide", hGuideSide, ...
    "hLblT", hLblT, ...
    "hLblTz", hLblTz, ...
    "hLblTx", hLblTx, ...
    "hLblW", hLblW, ...
    "hLblDz", hLblDz, ...
    "hResStdDyn", hResStdDyn, ...
    "hResThmDyn", hResThmDyn, ...
    "hResVert", hResVert, ...
    "hDotStd", hDotStd, ...
    "hDotThm", hDotThm, ...
    "hDotDet", hDotDet, ...
    "hResTotLine", hResTotLine, ...
    "hResTiltLine", hResTiltLine, ...
    "hResGustLine", hResGustLine, ...
    "hResNowDot", hResNowDot, ...
    "hResNowLine", hResNowLine);
end

function updateDashboardFrame(k, s, g, showFullContext)
%UPDATEDASHBOARDFRAME Update all 3D, reserve, residual, and footer handles for frame k.
zk = s.zHist(k);
vzk = s.vzHist(k);
azk = s.azHist(k);
Tk = s.THist(k);
dzk = s.dzHist(k);
thRad = s.thetaHist(k);
thDeg = rad2deg(thRad);
detNorm = s.detNormHist(k);
resStdNow = s.resStdHist(k);
resThmNow = s.resThmHist(k);
Rmat = s.R_BI_hist(:, :, k);
zCoM = zk + s.skidClearance;

TvecI = Rmat*[0; 0; Tk];
TxVal = TvecI(1);
TzVal = TvecI(3);

% Single clean LaTeX equation line in sgtitle
g.sgHandle.String = sprintf( ...
    "$m\\ddot{z} = T\\cos\\theta + d_z - mg \\;\\Rightarrow\\; %.2f\\,\\ddot{z} = %.2f\\cos(%.1f^\\circ) %+.2f - %.2f \\;\\Rightarrow\\; a_z = %+.2f\\;\\mathrm{m/s^2}$", ...
    s.pStd.m, Tk, thDeg, dzk, s.pStd.W, azk);

% Fixed-width monospaced footer bar with explicit SI units
g.hFooter.String = sprintf( ...
    "[%-18s] | t=%5.2f s | z=%4.2f m | v_z=%+5.2f m/s | T_z=%4.2f N | T_x=%4.2f N | d_z=%+5.2f N | Res(0.75/0.90kg)=%+5.2f/%+5.2f N | cos^2(th)=%.3f", ...
    s.phaseNameHist(k), s.tVec(k), zk, vzk, TzVal, TxVal, dzk, resStdNow, resThmNow, detNorm);

% Single hgtransform update for 3D airframe + child rotor spins
M_tf = eye(4);
M_tf(1:3, 1:3) = Rmat;
M_tf(1:3, 4) = [0; 0; zCoM];
g.droneTf.Matrix = M_tf;

spinBase = 16.0*s.tVec(k);
for r = 1:4
    dirSign = 1 - 2*mod(r, 2);
    g.rotorTfs(r).Matrix = makehgtform("zrotate", dirSign*spinBase + r*pi/4);
end

% Dynamic ground shadow & vertical drop line
shScale = 1.0 + 0.045*zk;
shAlpha = max(0.14, 0.36 - 0.025*zk);
set(g.hShadow, ...
    XData=0.76*shScale*cos(thRad)*cos(s.shAng), ...
    YData=0.76*shScale*sin(s.shAng), ...
    FaceAlpha=shAlpha);
set(g.hDropLine, XData=[0, 0], YData=[0, 0], ZData=[0.015, zCoM]);

% Coupled horizontal ghost drift + leader line callout
if showFullContext
    set(g.hGhostTrail, XData=s.xGhostVis, YData=zeros(size(s.xGhostVis)), ...
        ZData=s.zHist + s.skidClearance);
elseif s.xGhostHist(k) > 0.05
    set(g.hGhostTrail, XData=s.xGhostVis(1:k), YData=zeros(1, k), ...
        ZData=s.zHist(1:k) + s.skidClearance);
else
    set(g.hGhostTrail, XData=NaN, YData=NaN, ZData=NaN);
end

if s.xGhostHist(k) > 0.05
    gx = s.xGhostVis(k);
    lblPos = [min(gx + 0.72, 2.35), -0.25, min(zCoM + 1.35, 9.15)];
    set(g.hGhostTether, XData=[0, gx], YData=[0, 0], ZData=[zCoM, zCoM], Visible="on");
    set(g.hGhostMarker, XData=gx, YData=0, ZData=zCoM, Visible="on");
    set(g.hGhostLeader, XData=[gx, lblPos(1)], YData=[0, lblPos(2)], ...
        ZData=[zCoM, lblPos(3)], Visible="on");
    set(g.hGhostLbl, Position=lblPos, ...
        String=sprintf("Coupled drift $x_{\\mathrm{2D}}=%.1f\\;\\mathrm{m}$", s.xGhostHist(k)), ...
        Visible="on");
else
    set(g.hGhostTether, Visible="off");
    set(g.hGhostMarker, Visible="off");
    set(g.hGhostLeader, Visible="off");
    set(g.hGhostLbl, Visible="off");
end

% Force vectors & decomposition rectangle
fs = s.fScale;
set(g.hQuivT, XData=0, YData=0, ZData=zCoM, ...
    UData=fs*TvecI(1), VData=fs*TvecI(2), WData=fs*TvecI(3));
set(g.hQuivTz, XData=0, YData=0, ZData=zCoM, ...
    UData=0, VData=0, WData=fs*TzVal);
set(g.hQuivW, XData=0, YData=0, ZData=zCoM, ...
    UData=0, VData=0, WData=-fs*s.pStd.W);

set(g.hLblT, Position=[fs*TvecI(1) + 0.16, 0, zCoM + fs*TvecI(3) + 0.16]);
set(g.hLblTz, Position=[-0.34, 0.06, zCoM + fs*TzVal + 0.14]);
set(g.hLblW, Position=[-0.34, -0.05, zCoM - fs*s.pStd.W - 0.22]);

if abs(TxVal) > 0.15
    set(g.hQuivTx, XData=0, YData=0, ZData=zCoM, ...
        UData=fs*TxVal, VData=0, WData=0, Visible="on");
    set(g.hGuideTop, XData=[0, fs*TxVal], YData=[0, 0], ...
        ZData=[zCoM + fs*TzVal, zCoM + fs*TzVal], Visible="on");
    set(g.hGuideSide, XData=[fs*TxVal, fs*TxVal], YData=[0, 0], ...
        ZData=[zCoM, zCoM + fs*TzVal], Visible="on");
    set(g.hLblTx, Position=[fs*TxVal + 0.18, 0, zCoM - 0.25], Visible="on");
else
    set(g.hQuivTx, UData=0, VData=0, WData=0, Visible="off");
    set(g.hGuideTop, Visible="off");
    set(g.hGuideSide, Visible="off");
    set(g.hLblTx, Visible="off");
end

if abs(dzk) > 1e-6
    dzLen = 3.0*fs*dzk;
    set(g.hQuivDz, XData=0.48, YData=0.14, ZData=zCoM + 0.08, ...
        UData=0, VData=0, WData=dzLen, Visible="on");
    set(g.hLblDz, Position=[0.62, 0.14, zCoM + 0.08 + dzLen - 0.16], Visible="on");
else
    set(g.hQuivDz, UData=0, VData=0, WData=0, Visible="off");
    set(g.hLblDz, Visible="off");
end

% Panel (b): Max Thrust Reserve (T_max*cos(theta) - mg) & Controllability
set(g.hResStdDyn, YData=s.resStdNominal - abs(dzk));
set(g.hResThmDyn, YData=s.resThmNominal - abs(dzk));
set(g.hResVert, XData=[thDeg, thDeg]);
set(g.hDotStd, XData=thDeg, YData=resStdNow);
set(g.hDotThm, XData=thDeg, YData=resThmNow);
set(g.hDotDet, XData=thDeg, YData=detNorm);

% Panel (c): Discrepancy trace Delta a_z(t)
if showFullContext
    set(g.hResTotLine, XData=s.tVec, YData=s.dAzTotalHist);
    set(g.hResTiltLine, XData=s.tVec, YData=s.dAzTiltHist);
    set(g.hResGustLine, XData=s.tVec, YData=s.dAzGustHist);
else
    set(g.hResTotLine, XData=s.tVec(1:k), YData=s.dAzTotalHist(1:k));
    set(g.hResTiltLine, XData=s.tVec(1:k), YData=s.dAzTiltHist(1:k));
    set(g.hResGustLine, XData=s.tVec(1:k), YData=s.dAzGustHist(1:k));
end
set(g.hResNowDot, XData=s.tVec(k), YData=s.dAzTotalHist(k));
set(g.hResNowLine, XData=[s.tVec(k), s.tVec(k)]);
end

function [T, d_z, phi, theta, psi, phaseName] = flightProfileV3(t)
%FLIGHTPROFILEV3 Smooth 3-phase flight sequence over [0, 10] s.
phi = 0;
psi = 0;

if t < 2.0
    T = 8.00;
    d_z = 0.0;
    theta = 0.0;
    phaseName = "Phase 1: Lift-Off";
elseif t < 6.0
    T = 8.00;
    d_z = 0.0;
    sRamp = smoothStep01((t - 2.0)/1.2);
    theta = deg2rad(30.0)*sRamp;
    phaseName = "Phase 2: Pitch 30d";
else
    T = 7.80;
    d_z = -0.45;
    sBack = smoothStep01((t - 6.0)/1.2);
    theta = deg2rad(30.0)*(1 - sBack);
    phaseName = "Phase 3: Downdraft";
end
end

function dx = horizGhostRhs(xh, T, theta, p)
%HORIZGHOSTRHS Coupled 1D horizontal drift dynamics implied by pitch theta.
vx = xh(2);
dragForce = 0.5*p.rho*p.CdA*vx*abs(vx);
ax = (T*sin(theta) - dragForce)/p.m;
dx = [vx; ax];
end

function s = smoothStep01(u)
%SMOOTHSTEP01 Quintic minimum-jerk interpolation from 0 to 1.
uClamped = min(max(u, 0), 1);
s = uClamped^3*(10 - 15*uClamped + 6*uClamped^2);
end

function [droneTf, rotorTfs] = buildQuadcopterAssembly(ax, colChassis, colFront, colRear, colNose, colDark, skidH)
%BUILDQUADCOPTERASSEMBLY Create a shaded 3D X-frame quadcopter under one hgtransform.
droneTf = hgtransform(Parent=ax);

hx = 0.25;
hy = 0.17;
hzBot = -0.05;
hzTop = 0.08;
verts = [ ...
    -hx, -hy, hzBot;  hx, -hy, hzBot;  hx,  hy, hzBot; -hx,  hy, hzBot; ...
    -hx*0.88, -hy*0.88, hzTop; hx*0.88, -hy*0.88, hzTop; ...
     hx*0.88,  hy*0.88, hzTop; -hx*0.88,  hy*0.88, hzTop];
faces = [ ...
    1, 2, 3, 4; ...
    5, 6, 7, 8; ...
    1, 2, 6, 5; ...
    2, 3, 7, 6; ...
    3, 4, 8, 7; ...
    4, 1, 5, 8];
patch(Parent=droneTf, Faces=faces, Vertices=verts, ...
    FaceColor=colChassis, EdgeColor=colDark, LineWidth=0.9, ...
    FaceLighting="gouraud", SpecularStrength=0.35, HandleVisibility="off");

chevVerts = [ ...
     0.12, -0.10, hzTop + 0.008; ...
     0.38,  0.00, hzTop + 0.008; ...
     0.12,  0.10, hzTop + 0.008; ...
     0.19,  0.00, hzTop + 0.008];
patch(Parent=droneTf, Faces=[1, 2, 4; 4, 2, 3], Vertices=chevVerts, ...
    FaceColor=colNose, EdgeColor="w", LineWidth=0.8, ...
    FaceLighting="none", HandleVisibility="off");

skidY = 0.25;
skidX = 0.34;
for sgn = [-1, 1]
    yRail = sgn*skidY;
    addTube(droneTf, [-skidX, yRail, -skidH], [skidX, yRail, -skidH], 0.018, colDark);
    addTube(droneTf, [ 0.14, sgn*0.12, hzBot], [ 0.18, yRail, -skidH], 0.016, colDark);
    addTube(droneTf, [-0.14, sgn*0.12, hzBot], [-0.18, yRail, -skidH], 0.016, colDark);
end

armLen = 0.78;
rotorRad = 0.34;
armAngDeg = [45, -45, 135, -135];
bellColors = {colFront, colFront, colRear, colRear};
discAng = linspace(0, 2*pi, 48);
[cxBell, cyBell, czBell] = cylinder(0.068, 20);
czBell = 0.105*czBell - 0.015;

rotorTfs = gobjects(1, 4);
for r = 1:4
    tipX = armLen*cosd(armAngDeg(r));
    tipY = armLen*sind(armAngDeg(r));

    addTube(droneTf, [0, 0, 0.01], [tipX, tipY, 0.01], 0.028, colChassis);

    surf(cxBell + tipX, cyBell + tipY, czBell, ...
        Parent=droneTf, FaceColor=bellColors{r}, EdgeColor="none", ...
        FaceLighting="gouraud", SpecularStrength=0.65, HandleVisibility="off");
    patch(0.068*cos(discAng) + tipX, 0.068*sin(discAng) + tipY, ...
        0.090*ones(size(discAng)), bellColors{r}, Parent=droneTf, ...
        EdgeColor=colDark, LineWidth=0.6, FaceLighting="gouraud", ...
        HandleVisibility="off");

    zDisc = 0.115;
    patch(rotorRad*cos(discAng) + tipX, rotorRad*sin(discAng) + tipY, ...
        zDisc*ones(size(discAng)), bellColors{r}, Parent=droneTf, ...
        FaceAlpha=0.26, EdgeColor=bellColors{r}, LineWidth=1.6, ...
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
%ADDTUBE Draw a shaded cylindrical tube between 3D points p1 and p2.
vec = p2 - p1;
len = norm(vec);
if len < 1e-9
    return;
end
u = vec/len;

[cx, cy, cz] = cylinder(radius, 14);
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

X = [ptsTop(1, :); ptsBot(1, :)];
Y = [ptsTop(2, :); ptsBot(2, :)];
Z = [ptsTop(3, :); ptsBot(3, :)];

surf(X, Y, Z, Parent=parentTf, FaceColor=colorRgb, EdgeColor="none", ...
    FaceLighting="gouraud", SpecularStrength=0.45, HandleVisibility="off");
end
