%% Module 01 (v2): Publication-Grade Synchronized 3D Quadcopter & Physics Dashboard
% Renders a 10-second, 30 fps, 1080p synchronized 3D ENU/FLU quadcopter
% digital twin using a single hgtransform 3D airframe (chassis, tube arms,
% motor bells, landing skids, front nose chevron, spinning rotor discs,
% Gouraud lighting, camlight, dynamic ground shadow) and exports:
%   - figures/m01_live_3d_demo_v2.mp4  (MPEG-4, 30 fps, 1920x1080, 10.0 s)
%   - figures/m01_live_3d_keyframes.png (3-keyframe storyboard summary strip)
%
% Smooth 3-Phase Flight Sequence (10.0 s):
%   Phase 1 (0.0 - 2.0 s): Level lift-off (T = 8.00 N, theta = 0 deg, d_z = 0)
%   Phase 2 (2.0 - 6.0 s): Smooth pitch ramp to theta = 30 deg (lateral thrust
%                          loss; 1D vertical slice with x-translation held)
%   Phase 3 (6.0 - 10.0 s): Return to theta = 0 deg under downdraft
%                           d_z = -0.45 N (T = 7.80 N), reversing climb to descent

%% 1. Environment, Paths & Palette
scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end

figDir = fullfile(scriptDir, "figures");
if ~exist(figDir, "dir")
    mkdir(figDir);
end

mp4Path = fullfile(figDir, "m01_live_3d_demo_v2.mp4");
stripPath = fullfile(figDir, "m01_live_3d_keyframes.png");

% Colorblind-safe Okabe-Ito palette
oiBlue = [0.000, 0.447, 0.698];       % #0072B2 Total Thrust T / Phase 1
oiGreen = [0.000, 0.620, 0.451];      % #009E73 Vertical Projection T_z
oiOrange = [0.902, 0.624, 0.000];     % #E69F00 Lateral Projection T_x / Front Rotors / Phase 2
oiVermillion = [0.835, 0.369, 0.000]; % #D55E00 Weight W / Nose Chevron / Live Dot
oiSky = [0.337, 0.706, 0.914];        % #56B4E9 Rear Rotors
oiPurple = [0.800, 0.475, 0.655];     % #CC79A7 Downdraft d_z / Phase 3
oiCharcoal = [0.160, 0.180, 0.210];   % Chassis & arms
oiBlack = [0.080, 0.080, 0.080];
oiGrey = [0.580, 0.580, 0.580];

%% 2. Simulate Exact 10-Second Physics via +drone/vertical_rhs.m (RK4)
p = drone.params("standard");

fps = 30;
durationSec = 10.0;
numFrames = round(fps*durationSec);
dt = 1/fps;
tVec = (0:(numFrames - 1))*dt;

zHist = zeros(1, numFrames);
vzHist = zeros(1, numFrames);
azHist = zeros(1, numFrames);
THist = zeros(1, numFrames);
dzHist = zeros(1, numFrames);
thetaHist = zeros(1, numFrames);
phiHist = zeros(1, numFrames);
psiHist = zeros(1, numFrames);
ratioHist = zeros(1, numFrames);
detNormHist = zeros(1, numFrames);
R_BI_hist = zeros(3, 3, numFrames);
phaseIdHist = zeros(1, numFrames);
phaseNameHist = strings(1, numFrames);

xState = [0.0; 0.0]; % Launch from ground pad [z = 0 m; v_z = 0 m/s]

for k = 1:numFrames
    tk = tVec(k);
    [Tk, dzk, phik, thetak, psik, pId, pName] = flightProfileV2(tk);
    [xdotk, ~, auxk] = drone.vertical_rhs(xState, Tk, dzk, p, ...
        phi=phik, theta=thetak, psi=psik);

    zHist(k) = xState(1);
    vzHist(k) = xState(2);
    azHist(k) = xdotk(2);
    THist(k) = Tk;
    dzHist(k) = dzk;
    thetaHist(k) = thetak;
    phiHist(k) = phik;
    psiHist(k) = psik;
    ratioHist(k) = auxk.T_hover_tilt/p.W;
    detNormHist(k) = (cos(phik)*cos(thetak))^2;
    R_BI_hist(:, :, k) = auxk.R_BI;
    phaseIdHist(k) = pId;
    phaseNameHist(k) = pName;

    if k < numFrames
        [T1, dz1, phi1, th1, psi1] = flightProfileV2(tk);
        [T2, dz2, phi2, th2, psi2] = flightProfileV2(tk + 0.5*dt);
        [T4, dz4, phi4, th4, psi4] = flightProfileV2(tk + dt);

        k1 = drone.vertical_rhs(xState, T1, dz1, p, phi=phi1, theta=th1, psi=psi1);
        k2 = drone.vertical_rhs(xState + 0.5*dt*k1, T2, dz2, p, phi=phi2, theta=th2, psi=psi2);
        k3 = drone.vertical_rhs(xState + 0.5*dt*k2, T2, dz2, p, phi=phi2, theta=th2, psi=psi2);
        k4 = drone.vertical_rhs(xState + dt*k3, T4, dz4, p, phi=phi4, theta=th4, psi=psi4);

        xState = xState + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
        xState(1) = max(0, xState(1));
    end
end

fprintf("v2 trajectory: z in [%.2f, %.2f] m, v_z in [%.2f, %.2f] m/s, apex at t = %.2f s.\n", ...
    min(zHist), max(zHist), min(vzHist), max(vzHist), tVec(find(zHist == max(zHist), 1)));

%% 3. Create 16:9 Live Dashboard Window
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
    Name="Module 01 (v2) - Live 3D Quadcopter Digital Twin", ...
    Color="w", ...
    Units="pixels", ...
    Position=[winX, winY, winW, winH]);

tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact");

% Live 2-line LaTeX equation header via sgtitle
sgHandle = sgtitle(fig, ...
    ["Module 01 Live 3D Digital Twin", "$m\ddot{z} = T\cos\theta + d_z - mg$"], ...
    Interpreter="latex", FontSize=11.5, Color=oiBlack);

%% 4. Tile 1 (Left, [2 1] span): 3D hgtransform Quadcopter + Force Vectors
ax3d = nexttile(tl, 1, [2, 1]);
hold(ax3d, "on");
grid(ax3d, "on");
ax3d.GridAlpha = 0.22;
set(ax3d, Color="w", TickLabelInterpreter="latex", FontSize=9.5, Box="on");

% Ground launch pad at z = 0
padAng = linspace(0, 2*pi, 96);
patch(ax3d, 1.50*cos(padAng), 1.50*sin(padAng), zeros(size(padAng)), ...
    [0.95, 0.96, 0.97], EdgeColor=[0.72, 0.74, 0.76], LineWidth=1.2, ...
    FaceLighting="none", HandleVisibility="off");
plot3(ax3d, 0.85*cos(padAng), 0.85*sin(padAng), 0.008*ones(size(padAng)), ...
    "--", Color=[0.72, 0.74, 0.76], LineWidth=1.0, HandleVisibility="off");
plot3(ax3d, [-1.35, 1.35], [0, 0], [0.008, 0.008], ":", Color=oiGrey, HandleVisibility="off");
plot3(ax3d, [0, 0], [-1.35, 1.35], [0.008, 0.008], ":", Color=oiGrey, HandleVisibility="off");
text(ax3d, 1.58, 0, 0.08, "$+X_{\mathcal{I}}$ (Fwd)", Interpreter="latex", ...
    FontSize=9.0, Color=oiBlack);

% Dynamic soft grey shadow ellipse on z = 0
shAng = linspace(0, 2*pi, 64);
hShadow = patch(ax3d, 0.75*cos(shAng), 0.75*sin(shAng), 0.015*ones(size(shAng)), ...
    [0.45, 0.48, 0.52], FaceAlpha=0.35, EdgeColor="none", ...
    FaceLighting="none", HandleVisibility="off");

% Subtle dashed vertical line from drone down to ground shadow
hDropLine = plot3(ax3d, [0, 0], [0, 0], [0.015, 0.24], "--", Color=oiGrey, ...
    LineWidth=1.25, HandleVisibility="off");

% Build 3D X-frame quadcopter under a single hgtransform node
skidClearance = 0.24; % Skids sit at z_body = -0.24 so z = 0 rests cleanly on pad
[droneTf, rotorTfs] = buildQuadcopterAssembly(ax3d, oiCharcoal, oiOrange, oiSky, ...
    oiVermillion, oiBlack, skidClearance);

% Gouraud lighting + camlight + soft key fill light
lighting(ax3d, "gouraud");
camlight(ax3d, "headlight");
light(ax3d, Position=[5, -5, 13], Style="local", Color=[0.72, 0.72, 0.75]);

% Live quiver3 force vectors (AutoScale off -> exact physical scale)
fScale = 0.25; % 0.25 m per Newton
hQuivT = quiver3(ax3d, 0, 0, 0, 0, 0, 1, 0, Color=oiBlue, LineWidth=2.9, ...
    MaxHeadSize=0.45, DisplayName="Total Thrust $\mathbf{T}$");
hQuivTz = quiver3(ax3d, 0, 0, 0, 0, 0, 1, 0, Color=oiGreen, LineWidth=2.6, ...
    MaxHeadSize=0.45, DisplayName="Vertical $T_z = T\cos\phi\cos\theta$");
hQuivTx = quiver3(ax3d, 0, 0, 0, 0, 0, 0, 0, Color=oiOrange, LineWidth=2.6, ...
    MaxHeadSize=0.50, DisplayName="Lateral $T_x = T\sin\theta$");
hQuivW = quiver3(ax3d, 0, 0, 0, 0, 0, -1, 0, Color=oiVermillion, LineWidth=2.6, ...
    MaxHeadSize=0.45, DisplayName="Weight $W = mg$");
hQuivDz = quiver3(ax3d, 0, 0, 0, 0, 0, 0, 0, Color=oiPurple, LineWidth=2.8, ...
    MaxHeadSize=0.60, DisplayName="Downdraft $d_z$ (scaled $3\times$)");

% Vector decomposition rectangle guides (dashed)
hGuideTop = plot3(ax3d, [0, 0], [0, 0], [0, 0], ":", Color=oiGreen, ...
    LineWidth=1.3, HandleVisibility="off");
hGuideSide = plot3(ax3d, [0, 0], [0, 0], [0, 0], ":", Color=oiOrange, ...
    LineWidth=1.3, HandleVisibility="off");

% Live compact 3D vector labels near tips
hLblT = text(ax3d, 0, 0, 0, "$\mathbf{T}$", Interpreter="latex", FontSize=9.5, ...
    Color=oiBlue, FontWeight="bold", BackgroundColor=[1, 1, 1, 0.72], Margin=1);
hLblTz = text(ax3d, 0, 0, 0, "$T_z$", Interpreter="latex", FontSize=9.0, ...
    Color=oiGreen, BackgroundColor=[1, 1, 1, 0.72], Margin=1);
hLblTx = text(ax3d, 0, 0, 0, "$T_x$", Interpreter="latex", FontSize=9.0, ...
    Color=oiOrange, BackgroundColor=[1, 1, 1, 0.72], Margin=1, Visible="off");
hLblW = text(ax3d, 0, 0, 0, "$W$", Interpreter="latex", FontSize=9.0, ...
    Color=oiVermillion, BackgroundColor=[1, 1, 1, 0.72], Margin=1);
hLblDz = text(ax3d, 0, 0, 0, "$d_z$", Interpreter="latex", FontSize=9.0, ...
    Color=oiPurple, BackgroundColor=[1, 1, 1, 0.75], Margin=1, Visible="off");

% Phase 2 lateral thrust-loss callout banner pinned neatly inside top-left of Tile 1
hSliceNote = text(ax3d, 0.02, 0.98, "", Units="normalized", Interpreter="latex", ...
    FontSize=8.8, Color=oiBlack, VerticalAlignment="top", ...
    BackgroundColor=[1.00, 0.97, 0.90, 0.92], EdgeColor=oiOrange, Margin=4, ...
    Visible="off");

xlabel(ax3d, "$X_{\mathcal{I}}$ (East / Fwd) $[\mathrm{m}]$", Interpreter="latex", FontSize=10);
ylabel(ax3d, "$Y_{\mathcal{I}}$ (North / Left) $[\mathrm{m}]$", Interpreter="latex", FontSize=10);
zlabel(ax3d, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=10);
title(ax3d, "(a) Live 3D Quadcopter (ENU/FLU) \& Force Decomposition", ...
    Interpreter="latex", FontSize=11);

xlim(ax3d, [-2.55, 2.55]);
ylim(ax3d, [-2.55, 2.55]);
zlim(ax3d, [0, 9.8]);
view(ax3d, [-34, 21]);

% Fixed outer legend positioned cleanly above/below 3D axes so it never overlaps the drone
lgd3d = legend(ax3d, Orientation="horizontal", NumColumns=3, ...
    Interpreter="latex", FontSize=8.3, Box="on");
lgd3d.Location = "southoutside";

%% 5. Tile 2 (Top-Right): Hover Thrust Multiplier + Live T_loss & Controllability
axRatio = nexttile(tl, 2);
hold(axRatio, "on");
grid(axRatio, "on");
axRatio.GridAlpha = 0.24;

thetaGrid = linspace(0, 62, 260);
plot(axRatio, thetaGrid, 1./cosd(thetaGrid), Color=oiBlue, LineWidth=2.1, ...
    DisplayName="$\phi = 0^\circ$");
plot(axRatio, thetaGrid, 1./(cosd(15).*cosd(thetaGrid)), "--", Color=oiGreen, ...
    LineWidth=1.6, DisplayName="$\phi = 15^\circ$");
plot(axRatio, thetaGrid, 1./(cosd(30).*cosd(thetaGrid)), "-.", Color=oiOrange, ...
    LineWidth=1.6, DisplayName="$\phi = 30^\circ$");
yline(axRatio, p.TWR, ":", Color=oiBlack, LineWidth=1.3, ...
    DisplayName="Standard $\mathrm{TWR}=2.00$");

% Key tilt reference annotations
plot(axRatio, 30, 1/cosd(30), "o", MarkerSize=5.5, MarkerFaceColor=oiBlue, ...
    MarkerEdgeColor="w", HandleVisibility="off");
text(axRatio, 31.5, 1/cosd(30) - 0.12, "$+15.5\%\;(30^\circ)$", ...
    Interpreter="latex", FontSize=8.5, Color=oiBlue);
plot(axRatio, 45, 1/cosd(45), "o", MarkerSize=5.5, MarkerFaceColor=oiBlue, ...
    MarkerEdgeColor="w", HandleVisibility="off");
text(axRatio, 46.5, 1/cosd(45) - 0.10, "$+41.4\%\;(45^\circ)$", ...
    Interpreter="latex", FontSize=8.5, Color=oiBlue);

% Moving tracker dot + vertical drop guide
hRatioGuide = plot(axRatio, [0, 0], [0.90, 1.0], ":", Color=oiVermillion, ...
    LineWidth=1.3, HandleVisibility="off");
hRatioDot = plot(axRatio, 0, 1.0, "o", MarkerSize=10, ...
    MarkerFaceColor=oiVermillion, MarkerEdgeColor="w", LineWidth=1.6, ...
    DisplayName="Live Drone State");

% Live callout box showing T_loss % and normalized controllability cos^2(phi)*cos^2(theta)
hRatioCallout = text(axRatio, 0.98, 0.96, "", Units="normalized", ...
    Interpreter="latex", FontSize=8.5, Color=oiBlack, ...
    HorizontalAlignment="right", VerticalAlignment="top", ...
    BackgroundColor=[1, 1, 1, 0.92], EdgeColor=oiGrey, Margin=3);

xlabel(axRatio, "Pitch Angle $\theta\;[\mathrm{deg}]$", Interpreter="latex", FontSize=10);
ylabel(axRatio, "$T_{\mathrm{hover}}/W = 1/(\cos\phi\cos\theta)$", Interpreter="latex", FontSize=10);
title(axRatio, "(b) Tilt Hover Penalty \& Controllability Margin", Interpreter="latex", FontSize=11);
% Pad x-limits left of 0 deg so the marker at theta = 0 never clips the y-axis
xlim(axRatio, [-3.0, 63.0]);
ylim(axRatio, [0.90, 2.52]);
legend(axRatio, Location="northwest", Interpreter="latex", FontSize=7.8, Box="on");
set(axRatio, TickLabelInterpreter="latex", FontSize=9.2, Box="on");

%% 6. Tile 3 (Bottom-Right): Live Phase Portrait (z, v_z)
axPhase = nexttile(tl, 4);
hold(axPhase, "on");
grid(axPhase, "on");
axPhase.GridAlpha = 0.24;

% Background quiver vector field (nominal climb field)
[Zq, Vq] = meshgrid(linspace(0.4, 8.6, 13), linspace(-1.0, 2.2, 9));
dZq = Vq;
dVq = ((8.00 - p.W)/p.m)*ones(size(Vq));
nq = hypot(dZq/9.0, dVq/3.5);
nq(nq == 0) = 1;
quiver(axPhase, Zq, Vq, (dZq/9.0)./nq, (dVq/3.5)./nq, 0.48, ...
    Color=[0.78, 0.78, 0.78], LineWidth=0.8, HandleVisibility="off");

% Hover equilibrium manifold v_z = 0
yline(axPhase, 0, "--", Color=oiBlack, LineWidth=1.15, ...
    DisplayName="Hover Manifold ($v_z=0$)");

% Faint full-trajectory guide + live phase-colored trails + moving head
plot(axPhase, zHist, vzHist, ":", Color=[0.72, 0.72, 0.72], LineWidth=1.1, ...
    HandleVisibility="off");
hTrail1 = plot(axPhase, NaN, NaN, "-", Color=oiBlue, LineWidth=2.6, ...
    DisplayName="Phase 1: Lift-Off ($0\text{--}2\;\mathrm{s}$)");
hTrail2 = plot(axPhase, NaN, NaN, "-", Color=oiOrange, LineWidth=2.6, ...
    DisplayName="Phase 2: Pitch $30^\circ$ ($2\text{--}6\;\mathrm{s}$)");
hTrail3 = plot(axPhase, NaN, NaN, "-", Color=oiPurple, LineWidth=2.6, ...
    DisplayName="Phase 3: Downdraft ($6\text{--}10\;\mathrm{s}$)");
hPhaseHead = plot(axPhase, zHist(1), vzHist(1), "o", MarkerSize=9.5, ...
    MarkerFaceColor=oiVermillion, MarkerEdgeColor="w", LineWidth=1.5, ...
    HandleVisibility="off");

% Live state badge in top-right of phase portrait
hPhaseBadge = text(axPhase, 0.98, 0.96, "", Units="normalized", ...
    Interpreter="latex", FontSize=8.5, Color=oiBlack, ...
    HorizontalAlignment="right", VerticalAlignment="top", ...
    BackgroundColor=[1, 1, 1, 0.90], EdgeColor=oiGrey, Margin=3);

xlabel(axPhase, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=10);
ylabel(axPhase, "Vertical Velocity $v_z\;[\mathrm{m/s}]$", Interpreter="latex", FontSize=10);
title(axPhase, "(c) Live Phase Portrait $(z(t),\,v_z(t))$", Interpreter="latex", FontSize=11);
xlim(axPhase, [-0.25, 9.0]);
ylim(axPhase, [-1.25, 2.45]);
legend(axPhase, Location="southwest", Interpreter="latex", FontSize=7.8, Box="on");
set(axPhase, TickLabelInterpreter="latex", FontSize=9.2, Box="on");

%% 7. Render Live Animation, Export 1080p MP4 & Capture 3 Keyframes
vw = VideoWriter(mp4Path, "MPEG-4");
vw.FrameRate = fps;
vw.Quality = 95;
open(vw);

% 3 representative keyframes: Phase 1 (1.40 s), Phase 2 (4.60 s), Phase 3 (7.80 s)
keyframeIndices = [43, 139, 235];
keyframeTitles = [ ...
    "Keyframe 1: Level Lift-Off ($t = 1.40\;\mathrm{s},\;\theta = 0^\circ$)", ...
    "Keyframe 2: Forward Pitch ($t = 4.60\;\mathrm{s},\;\theta = 30^\circ$)", ...
    "Keyframe 3: Downdraft Reversal ($t = 7.80\;\mathrm{s},\;d_z = -0.45\;\mathrm{N}$)"];
keyframeImgs = cell(1, 3);

fprintf("Rendering %d live frames at 1080p (%d fps) to:\n  %s\n", numFrames, fps, mp4Path);

try
    for k = 1:numFrames
        zk = zHist(k);
        vzk = vzHist(k);
        azk = azHist(k);
        Tk = THist(k);
        dzk = dzHist(k);
        thDeg = rad2deg(thetaHist(k));
        rk = ratioHist(k);
        detNorm = detNormHist(k);
        Rmat = R_BI_hist(:, :, k);
        pId = phaseIdHist(k);
        zCoM = zk + skidClearance;

        % 1) Update live 2-line LaTeX equation header (sgtitle)
        line1 = sprintf("\\textbf{[%s]} $\\;|\\;$ $t = %.2f\\;\\mathrm{s}$ $\\;|\\;$ $z = %.2f\\;\\mathrm{m},\\;v_z = %+.2f\\;\\mathrm{m/s}$", ...
            phaseNameHist(k), tVec(k), zk, vzk);
        line2 = sprintf("$m\\ddot{z} = T\\cos\\theta + d_z - mg \\;\\Rightarrow\\; %.2f\\,\\ddot{z} = %.2f\\cos(%.1f^\\circ) %+.2f - %.2f \\;\\Rightarrow\\; a_z = %+.2f\\;\\mathrm{m/s^2}$", ...
            p.m, Tk, thDeg, dzk, p.W, azk);
        sgHandle.String = [line1, line2];

        % 2) Single hgtransform update for entire 3D airframe
        M_tf = eye(4);
        M_tf(1:3, 1:3) = Rmat;
        M_tf(1:3, 4) = [0; 0; zCoM];
        droneTf.Matrix = M_tf;

        % Spin 4 propeller blades via child hgtransforms (CW/CCW pairs)
        spinBase = 16.0*tVec(k);
        for r = 1:4
            dirSign = 1 - 2*mod(r, 2);
            rotorTfs(r).Matrix = makehgtform("zrotate", dirSign*spinBase + r*pi/4);
        end

        % Dynamic soft grey shadow ellipse & vertical drop line
        shScale = 1.0 + 0.045*zk;
        shAlpha = max(0.14, 0.36 - 0.025*zk);
        set(hShadow, ...
            XData=0.78*shScale*cos(thetaHist(k))*cos(shAng), ...
            YData=0.78*shScale*sin(shAng), ...
            FaceAlpha=shAlpha);
        set(hDropLine, XData=[0, 0], YData=[0, 0], ZData=[0.015, zCoM]);

        % 3) Update live force vectors & decomposition guides
        TvecI = Rmat*[0; 0; Tk];
        TxVal = TvecI(1);
        TzVal = TvecI(3);

        set(hQuivT, XData=0, YData=0, ZData=zCoM, ...
            UData=fScale*TvecI(1), VData=fScale*TvecI(2), WData=fScale*TvecI(3));
        set(hQuivTz, XData=0, YData=0, ZData=zCoM, ...
            UData=0, VData=0, WData=fScale*TzVal);
        set(hQuivW, XData=0, YData=0, ZData=zCoM, ...
            UData=0, VData=0, WData=-fScale*p.W);

        % Position vector tip labels cleanly
        set(hLblT, Position=[fScale*TvecI(1) + 0.14, fScale*TvecI(2), zCoM + fScale*TvecI(3) + 0.12]);
        set(hLblTz, Position=[-0.28, 0.08, zCoM + fScale*TzVal + 0.12]);
        set(hLblW, Position=[-0.30, -0.05, zCoM - fScale*p.W - 0.18]);

        % Lateral thrust T_x = T*sin(theta) + dashed projection guides when tilted
        if abs(TxVal) > 0.15
            set(hQuivTx, XData=0, YData=0, ZData=zCoM, ...
                UData=fScale*TxVal, VData=0, WData=0, Visible="on");
            set(hGuideTop, ...
                XData=[0, fScale*TxVal], YData=[0, 0], ...
                ZData=[zCoM + fScale*TzVal, zCoM + fScale*TzVal], Visible="on");
            set(hGuideSide, ...
                XData=[fScale*TxVal, fScale*TxVal], YData=[0, 0], ...
                ZData=[zCoM, zCoM + fScale*TzVal], Visible="on");
            set(hLblTx, Position=[fScale*TxVal + 0.16, 0, zCoM - 0.12], Visible="on");
        else
            set(hQuivTx, UData=0, VData=0, WData=0, Visible="off");
            set(hGuideTop, Visible="off");
            set(hGuideSide, Visible="off");
            set(hLblTx, Visible="off");
        end

        % Downdraft disturbance vector d_z when active
        if abs(dzk) > 1e-6
            dzLen = 3.0*fScale*dzk;
            set(hQuivDz, XData=0.45, YData=0.15, ZData=zCoM + 0.10, ...
                UData=0, VData=0, WData=dzLen, Visible="on");
            set(hLblDz, Position=[0.56, 0.15, zCoM + 0.10 + dzLen - 0.14], Visible="on");
        else
            set(hQuivDz, UData=0, VData=0, WData=0, Visible="off");
            set(hLblDz, Visible="off");
        end

        % Phase 2 lateral thrust-loss annotation in 3D view
        if pId == 2
            tLossPct = 100*(1 - cos(thetaHist(k)));
            hSliceNote.String = [ ...
                "1D vertical slice; $x$-translation held", ...
                sprintf("$T_x = T\\sin\\theta = %.2f\\;\\mathrm{N}\\;(\\mathrm{vertical\\;loss}\\;= %.1f\\%%)$", ...
                    TxVal, tLossPct)];
            hSliceNote.Visible = "on";
        else
            hSliceNote.Visible = "off";
        end

        % 4) Update Tile 2: Hover multiplier tracker + live T_loss & controllability box
        tLossHoverPct = 100*(1 - cos(phiHist(k))*cos(thetaHist(k)));
        set(hRatioDot, XData=thDeg, YData=rk);
        set(hRatioGuide, XData=[thDeg, thDeg], YData=[0.90, rk]);
        hRatioCallout.String = [ ...
            sprintf("$\\theta = %.1f^\\circ,\\;T_{\\mathrm{hover}}/W = %.3f$", thDeg, rk), ...
            sprintf("$T_{\\mathrm{loss}} = %.1f\\%%$", tLossHoverPct), ...
            sprintf("$|\\det(\\mathcal{C})|/b_0^2 = \\cos^2\\phi\\cos^2\\theta = %.3f$", detNorm)];

        % 5) Update Tile 3: Phase-colored trail & head marker
        idx1 = find(phaseIdHist(1:k) == 1);
        idx2 = find(phaseIdHist(1:k) == 2);
        idx3 = find(phaseIdHist(1:k) == 3);

        if ~isempty(idx1)
            set(hTrail1, XData=zHist(idx1), YData=vzHist(idx1));
        end
        if ~isempty(idx2)
            s2 = max(1, idx2(1) - 1);
            set(hTrail2, XData=zHist(s2:idx2(end)), YData=vzHist(s2:idx2(end)));
        end
        if ~isempty(idx3)
            s3 = max(1, idx3(1) - 1);
            set(hTrail3, XData=zHist(s3:idx3(end)), YData=vzHist(s3:idx3(end)));
        end
        set(hPhaseHead, XData=zk, YData=vzk);
        hPhaseBadge.String = sprintf("$z = %.2f\\;\\mathrm{m},\\;v_z = %+.2f\\;\\mathrm{m/s}$", zk, vzk);

        % Refresh live MATLAB figure window and capture crisp 1080p frame
        drawnow;
        fr = getframe(fig);
        rgb1080 = fr.cdata;
        if size(rgb1080, 1) ~= 1080 || size(rgb1080, 2) ~= 1920
            rgb1080 = imresize(rgb1080, [1080, 1920], "lanczos3");
        end
        writeVideo(vw, rgb1080);

        % Store exact keyframe snapshots
        kfMatch = find(keyframeIndices == k, 1);
        if ~isempty(kfMatch)
            keyframeImgs{kfMatch} = rgb1080;
        end
    end
catch ME
    close(vw);
    rethrow(ME);
end

close(vw);

%% 8. Export 3-Keyframe Publication Summary Strip (m01_live_3d_keyframes.png)
figStrip = figure(Visible="off", Color="w", Units="inches", Position=[0, 0, 18.0, 4.2]);
tlStrip = tiledlayout(figStrip, 1, 3, TileSpacing="compact", Padding="compact");
title(tlStrip, "Module 01 Live 3D Quadcopter Digital Twin --- 3-Phase Keyframe Summary", ...
    Interpreter="latex", FontSize=14, Color=oiBlack);

for j = 1:3
    axS = nexttile(tlStrip, j);
    imshow(keyframeImgs{j}, Parent=axS, Border="tight");
    title(axS, keyframeTitles(j), Interpreter="latex", FontSize=10.5, Color=oiBlack);
    box(axS, "on");
    axS.Visible = "on";
    axS.XTick = [];
    axS.YTick = [];
    axS.XColor = [0.75, 0.75, 0.75];
    axS.YColor = [0.75, 0.75, 0.75];
    axS.LineWidth = 1.0;
end

exportgraphics(figStrip, stripPath, Resolution=300);
close(figStrip);

% Bring live 3D figure window to the front for interactive viewing
figure(fig);
drawnow;

mp4Info = dir(mp4Path);
stripInfo = dir(stripPath);
fprintf("Export complete (live figure kept open in foreground):\n");
fprintf("  MP4:       %s (%.2f MB, 1920x1080, %d fps, %.1f s)\n", ...
    mp4Path, mp4Info.bytes/1e6, fps, durationSec);
fprintf("  Keyframes: %s (%.2f MB)\n", stripPath, stripInfo.bytes/1e6);

%% Local Helper Functions
function [T, d_z, phi, theta, psi, phaseId, phaseName] = flightProfileV2(t)
%FLIGHTPROFILEV2 Smooth 3-phase flight sequence over [0, 10] s.
phi = 0;
psi = 0;

if t < 2.0
    % Phase 1 (0-2 s): Level lift-off (T = 8.00 N, theta = 0 deg, d_z = 0)
    T = 8.00;
    d_z = 0.0;
    theta = 0.0;
    phaseId = 1;
    phaseName = "Phase 1: Level Lift-Off";
elseif t < 6.0
    % Phase 2 (2-6 s): Smooth pitch ramp to 30 deg & hold
    T = 8.00;
    d_z = 0.0;
    sRamp = smoothStep01((t - 2.0)/1.2);
    theta = deg2rad(30.0)*sRamp;
    phaseId = 2;
    phaseName = "Phase 2: Pitch Forward (30 deg)";
else
    % Phase 3 (6-10 s): Return to 0 deg under downdraft d_z = -0.45 N
    T = 7.80;
    d_z = -0.45;
    sBack = smoothStep01((t - 6.0)/1.2);
    theta = deg2rad(30.0)*(1 - sBack);
    phaseId = 3;
    phaseName = "Phase 3: Downdraft Reversal";
end
end

function s = smoothStep01(u)
%SMOOTHSTEP01 Quintic minimum-jerk interpolation from 0 to 1.
uClamped = min(max(u, 0), 1);
s = uClamped^3*(10 - 15*uClamped + 6*uClamped^2);
end

function [droneTf, rotorTfs] = buildQuadcopterAssembly(ax, colChassis, colFront, colRear, colNose, colDark, skidH)
%BUILDQUADCOPTERASSEMBLY Create a shaded 3D X-frame quadcopter under one hgtransform.
droneTf = hgtransform(Parent=ax);

% 1) Central shaded chassis box (patch)
hx = 0.25;
hy = 0.17;
hzBot = -0.05;
hzTop = 0.08;
verts = [ ...
    -hx, -hy, hzBot;  hx, -hy, hzBot;  hx,  hy, hzBot; -hx,  hy, hzBot; ...
    -hx*0.88, -hy*0.88, hzTop; hx*0.88, -hy*0.88, hzTop; ...
     hx*0.88,  hy*0.88, hzTop; -hx*0.88,  hy*0.88, hzTop];
faces = [ ...
    1, 2, 3, 4; ... % bottom
    5, 6, 7, 8; ... % top
    1, 2, 6, 5; ... % right
    2, 3, 7, 6; ... % front
    3, 4, 8, 7; ... % left
    4, 1, 5, 8];    % rear
patch(Parent=droneTf, Faces=faces, Vertices=verts, ...
    FaceColor=colChassis, EdgeColor=colDark, LineWidth=0.9, ...
    FaceLighting="gouraud", SpecularStrength=0.35, HandleVisibility="off");

% 2) Bright front-nose chevron marking +x_B
chevVerts = [ ...
     0.12, -0.10, hzTop + 0.008; ...
     0.38,  0.00, hzTop + 0.008; ...
     0.12,  0.10, hzTop + 0.008; ...
     0.19,  0.00, hzTop + 0.008];
patch(Parent=droneTf, Faces=[1, 2, 4; 4, 2, 3], Vertices=chevVerts, ...
    FaceColor=colNose, EdgeColor="w", LineWidth=0.8, ...
    FaceLighting="none", HandleVisibility="off");

% 3) Landing skids (2 horizontal rails + 4 struts down to z_body = -skidH)
skidY = 0.25;
skidX = 0.34;
for sgn = [-1, 1]
    yRail = sgn*skidY;
    addTube(droneTf, [-skidX, yRail, -skidH], [skidX, yRail, -skidH], 0.018, colDark);
    addTube(droneTf, [ 0.14, sgn*0.12, hzBot], [ 0.18, yRail, -skidH], 0.016, colDark);
    addTube(droneTf, [-0.14, sgn*0.12, hzBot], [-0.18, yRail, -skidH], 0.016, colDark);
end

% 4) 4 cylindrical tube arms, 4 motor bells, and 4 translucent spinning rotors
armLen = 0.78;
rotorRad = 0.34;
armAngDeg = [45, -45, 135, -135]; % 1-2 front (Orange), 3-4 rear (Sky)
bellColors = {colFront, colFront, colRear, colRear};
discAng = linspace(0, 2*pi, 48);
[cxBell, cyBell, czBell] = cylinder(0.068, 20);
czBell = 0.105*czBell - 0.015;

rotorTfs = gobjects(1, 4);
for r = 1:4
    tipX = armLen*cosd(armAngDeg(r));
    tipY = armLen*sind(armAngDeg(r));

    % Cylindrical arm tube
    addTube(droneTf, [0, 0, 0.01], [tipX, tipY, 0.01], 0.028, colChassis);

    % Shaded motor bell + cap
    surf(cxBell + tipX, cyBell + tipY, czBell, ...
        Parent=droneTf, FaceColor=bellColors{r}, EdgeColor="none", ...
        FaceLighting="gouraud", SpecularStrength=0.65, HandleVisibility="off");
    patch(0.068*cos(discAng) + tipX, 0.068*sin(discAng) + tipY, ...
        0.090*ones(size(discAng)), bellColors{r}, Parent=droneTf, ...
        EdgeColor=colDark, LineWidth=0.6, FaceLighting="gouraud", ...
        HandleVisibility="off");

    % Translucent rotor disc
    zDisc = 0.115;
    patch(rotorRad*cos(discAng) + tipX, rotorRad*sin(discAng) + tipY, ...
        zDisc*ones(size(discAng)), bellColors{r}, Parent=droneTf, ...
        FaceAlpha=0.26, EdgeColor=bellColors{r}, LineWidth=1.6, ...
        FaceLighting="none", HandleVisibility="off");

    % Child hgtransform for spinning 2-blade propeller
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

% Build orthonormal basis aligning local +z with u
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
