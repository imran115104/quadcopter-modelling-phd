%% Module 01: Synchronized 3D Quadcopter + Live Physics Dashboard Animation
% Renders a 10-second, 30 fps, 1080p synchronized 3D ENU/FLU quadcopter
% simulation driven by +drone/params.m and +drone/vertical_rhs.m, exporting:
%   - figures/m01_live_3d_demo.mp4 (MPEG-4, 30 fps, 1920x1080, 10 s)
%   - figures/m01_live_3d_demo.gif (10 fps preview GIF, 960x540)
%
% Flight Sequence (10.0 s):
%   Phase 1 (0.0 - 2.2 s): Level lift-off (T = 8.00 N, theta = 0 deg, d_z = 0)
%   Phase 2 (2.2 - 6.2 s): Pitch forward to theta = 30 deg (thrust vector tilt)
%   Phase 3 (6.2 - 10.0 s): Downdraft disturbance (d_z = -0.45 N, T = 7.80 N)

%% 1. Environment & Output Paths
scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end

figDir = fullfile(scriptDir, "figures");
if ~exist(figDir, "dir")
    mkdir(figDir);
end

mp4Path = fullfile(figDir, "m01_live_3d_demo.mp4");
gifPath = fullfile(figDir, "m01_live_3d_demo.gif");

% Colorblind-safe Okabe-Ito palette
oiBlue = [0.000, 0.447, 0.698];       % #0072B2 (Total Thrust T)
oiVermillion = [0.835, 0.369, 0.000]; % #D55E00 (Weight mg / live marker)
oiGreen = [0.000, 0.620, 0.451];      % #009E73 (Vertical projection T*cos)
oiOrange = [0.902, 0.624, 0.000];     % #E69F00 (Front rotors)
oiSky = [0.337, 0.706, 0.914];        % #56B4E9 (Rear rotors)
oiPurple = [0.800, 0.475, 0.655];     % #CC79A7 (Downdraft d_z)
oiBlack = [0.102, 0.102, 0.102];      % #1A1A1A (Frame & axes)
oiGrey = [0.650, 0.650, 0.650];

%% 2. Simulate 10-Second Trajectory via +drone/vertical_rhs.m (RK4)
p = drone.params("standard");

fps = 30;
durationSec = 10.0;
numFrames = round(fps*durationSec);
dt = 1/fps;
tVec = (0:(numFrames - 1))*dt;

% Pre-allocate state and telemetry histories
zHist = zeros(1, numFrames);
vzHist = zeros(1, numFrames);
azHist = zeros(1, numFrames);
THist = zeros(1, numFrames);
dzHist = zeros(1, numFrames);
thetaHist = zeros(1, numFrames);
phiHist = zeros(1, numFrames);
psiHist = zeros(1, numFrames);
ratioHist = zeros(1, numFrames);
R_BI_hist = zeros(3, 3, numFrames);
phaseLabels = strings(1, numFrames);

xState = [0.0; 0.0]; % Launch from ground pad [z=0 m; v_z=0 m/s]

for k = 1:numFrames
    tk = tVec(k);
    [Tk, dzk, phik, thetak, psik, pLabel] = flightProfile(tk);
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
    R_BI_hist(:, :, k) = auxk.R_BI;
    phaseLabels(k) = pLabel;

    % Classic RK4 integration to next frame
    if k < numFrames
        [T1, dz1, phi1, th1, psi1] = flightProfile(tk);
        [T2, dz2, phi2, th2, psi2] = flightProfile(tk + 0.5*dt);
        [T4, dz4, phi4, th4, psi4] = flightProfile(tk + dt);

        k1 = drone.vertical_rhs(xState, T1, dz1, p, phi=phi1, theta=th1, psi=psi1);
        k2 = drone.vertical_rhs(xState + 0.5*dt*k1, T2, dz2, p, phi=phi2, theta=th2, psi=psi2);
        k3 = drone.vertical_rhs(xState + 0.5*dt*k2, T2, dz2, p, phi=phi2, theta=th2, psi=psi2);
        k4 = drone.vertical_rhs(xState + dt*k3, T4, dz4, p, phi=phi4, theta=th4, psi=psi4);

        xState = xState + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
        xState(1) = max(0, xState(1));
    end
end

fprintf("Trajectory simulated: z in [%.2f, %.2f] m, v_z in [%.2f, %.2f] m/s.\n", ...
    min(zHist), max(zHist), min(vzHist), max(vzHist));

%% 3. Build Synchronized 16:9 Live Dashboard Figure
scr = get(groot, "ScreenSize");
winW = min(1440, round(0.86*scr(3)));
winH = round(winW*9/16);
if winH > round(0.84*scr(4))
    winH = round(0.84*scr(4));
    winW = round(winH*16/9);
end
winX = max(30, round((scr(3) - winW)/2));
winY = max(50, round((scr(4) - winH)/2));

fig = figure( ...
    Name="Module 01 - Live 3D Quadcopter & Physics Dashboard", ...
    Color="w", ...
    Units="pixels", ...
    Position=[winX, winY, winW, winH], ...
    PaperUnits="inches", ...
    PaperPosition=[0, 0, 12, 6.75]);

tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact");
sgHandle = title(tl, "Module 01 Live Digital Twin — Initializing...", ...
    Interpreter="latex", FontSize=13.5, Color=oiBlack);

%% 4. Tile 1 (Left, [2 1] span): Live 3D Quadcopter (ENU/FLU)
ax3d = nexttile(tl, 1, [2, 1]);
hold(ax3d, "on");
grid(ax3d, "on");
ax3d.GridAlpha = 0.25;
set(ax3d, Color="w", TickLabelInterpreter="latex", FontSize=10, Box="on");

% Ground launch pad at z = 0 (ENU frame)
padAng = linspace(0, 2*pi, 80);
fill3(ax3d, 1.35*cos(padAng), 1.35*sin(padAng), zeros(size(padAng)), ...
    [0.94, 0.95, 0.96], EdgeColor=oiGrey, LineWidth=1.2, HandleVisibility="off");
plot3(ax3d, 0.70*cos(padAng), 0.70*sin(padAng), 0.01*ones(size(padAng)), ...
    "--", Color=oiGrey, LineWidth=1.0, HandleVisibility="off");
plot3(ax3d, [-1.1, 1.1], [0, 0], [0.01, 0.01], ":", Color=oiGrey, HandleVisibility="off");
plot3(ax3d, [0, 0], [-1.1, 1.1], [0.01, 0.01], ":", Color=oiGrey, HandleVisibility="off");
text(ax3d, 1.45, 0, 0.08, "$+X$ (Forward/East)", Interpreter="latex", ...
    FontSize=9, Color=oiBlack);

% Quadcopter body-frame geometry (FLU: +x forward, +y left, +z up)
armHalf = 0.82; % Visual half-span [m] for clear 3D readability
rotorRad = 0.34;
armAngDeg = [45, -45, 135, -135]; % Rotors 1-2 front (Orange), 3-4 rear (Sky)
armTipsBody = [armHalf*cosd(armAngDeg); armHalf*sind(armAngDeg); zeros(1, 4)];
discAng = linspace(0, 2*pi, 48);
discUnit = [rotorRad*cos(discAng); rotorRad*sin(discAng); zeros(size(discAng))];
hubAng = linspace(0, 2*pi, 24);
hubBody = [0.22*cos(hubAng); 0.16*sin(hubAng); zeros(size(hubAng))];

% Shadow projection & vertical drop line
hDropLine = plot3(ax3d, [0, 0], [0, 0], [0, 0], ":", Color=oiGrey, ...
    LineWidth=1.4, HandleVisibility="off");
hShadow = plot3(ax3d, 0, 0, 0.02, "o", MarkerSize=8, MarkerFaceColor=[0.78, 0.78, 0.78], ...
    MarkerEdgeColor=oiGrey, HandleVisibility="off");

% X-frame arms, center body, forward nose indicator, and 4 rotor discs
hArm1 = plot3(ax3d, [0, 0], [0, 0], [0, 0], "-", Color=oiBlack, ...
    LineWidth=3.8, HandleVisibility="off");
hArm2 = plot3(ax3d, [0, 0], [0, 0], [0, 0], "-", Color=oiBlack, ...
    LineWidth=3.8, HandleVisibility="off");
hHub = fill3(ax3d, zeros(size(hubAng)), zeros(size(hubAng)), zeros(size(hubAng)), ...
    oiBlack, EdgeColor="w", LineWidth=0.8, HandleVisibility="off");
hNose = plot3(ax3d, [0, 0], [0, 0], [0, 0], "-", Color=oiVermillion, ...
    LineWidth=3.0, HandleVisibility="off");

hRotors = gobjects(1, 4);
hBlades = gobjects(1, 4);
rotorColors = {oiOrange, oiOrange, oiSky, oiSky};
for r = 1:4
    hRotors(r) = fill3(ax3d, zeros(size(discAng)), zeros(size(discAng)), ...
        zeros(size(discAng)), rotorColors{r}, FaceAlpha=0.32, ...
        EdgeColor=rotorColors{r}, LineWidth=1.8, HandleVisibility="off");
    hBlades(r) = plot3(ax3d, [0, 0], [0, 0], [0, 0], "-", ...
        Color=oiBlack, LineWidth=1.4, HandleVisibility="off");
end

% Force vectors (strict physical scale: 0.28 m per Newton, AutoScale off)
fScale = 0.28;
hQuivT = quiver3(ax3d, 0, 0, 0, 0, 0, 1, 0, Color=oiBlue, LineWidth=2.8, ...
    MaxHeadSize=0.45, DisplayName="Total Thrust $\mathbf{T}$");
hQuivTz = quiver3(ax3d, 0, 0, 0, 0, 0, 1, 0, Color=oiGreen, LineWidth=2.6, ...
    MaxHeadSize=0.45, DisplayName="Vertical Proj. $T\cos\phi\cos\theta$");
hQuivW = quiver3(ax3d, 0, 0, 0, 0, 0, -1, 0, Color=oiVermillion, LineWidth=2.6, ...
    MaxHeadSize=0.45, DisplayName="Weight $mg$");
hQuivDz = quiver3(ax3d, 0, 0, 0, 0, 0, 0, 0, Color=oiPurple, LineWidth=2.8, ...
    MaxHeadSize=0.60, DisplayName="Downdraft $d_z$ (scaled $3\times$)");
hProjGuide = plot3(ax3d, [0, 0], [0, 0], [0, 0], "--", Color=oiGreen, ...
    LineWidth=1.3, HandleVisibility="off");

% On-plot telemetry callout box pinned to top-left of 3D view
hHud3d = text(ax3d, 0.02, 0.98, "", Units="normalized", Interpreter="latex", ...
    FontSize=9.3, Color=oiBlack, VerticalAlignment="top", ...
    BackgroundColor=[1, 1, 1, 0.88], EdgeColor=oiGrey, Margin=4);

xlabel(ax3d, "$X_{\mathcal{I}}$ (East / Fwd) $[\mathrm{m}]$", Interpreter="latex", FontSize=10.5);
ylabel(ax3d, "$Y_{\mathcal{I}}$ (North / Left) $[\mathrm{m}]$", Interpreter="latex", FontSize=10.5);
zlabel(ax3d, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=10.5);
title(ax3d, "(a) Live 3D Quadcopter (ENU/FLU) \& Force Vectors", ...
    Interpreter="latex", FontSize=11.5);

xlim(ax3d, [-2.7, 2.7]);
ylim(ax3d, [-2.7, 2.7]);
zlim(ax3d, [0, 12.2]);
view(ax3d, [-34, 20]);
legend(ax3d, Location="northeast", Interpreter="latex", FontSize=8.8, Box="on");

%% 5. Tile 2 (Top-Right): Live Hover Thrust Ratio 1/(cos(phi)*cos(theta))
axRatio = nexttile(tl, 2);
hold(axRatio, "on");
grid(axRatio, "on");
axRatio.GridAlpha = 0.25;

thetaGrid = linspace(0, 62, 250);
plot(axRatio, thetaGrid, 1./cosd(thetaGrid), Color=oiBlue, LineWidth=2.1, ...
    DisplayName="$\phi = 0^\circ$");
plot(axRatio, thetaGrid, 1./(cosd(15).*cosd(thetaGrid)), "--", Color=oiGreen, ...
    LineWidth=1.6, DisplayName="$\phi = 15^\circ$");
plot(axRatio, thetaGrid, 1./(cosd(30).*cosd(thetaGrid)), "-.", Color=oiOrange, ...
    LineWidth=1.6, DisplayName="$\phi = 30^\circ$");
yline(axRatio, p.TWR, ":", Color=oiBlack, LineWidth=1.3, ...
    DisplayName="Standard $\mathrm{TWR}=2.00$");

% Reference annotations (+15.5% at 30 deg, +41.4% at 45 deg)
plot(axRatio, 30, 1/cosd(30), "o", MarkerSize=5.5, MarkerFaceColor=oiBlue, ...
    MarkerEdgeColor="w", HandleVisibility="off");
text(axRatio, 31.8, 1/cosd(30) - 0.11, "$+15.5\%\;(30^\circ)$", ...
    Interpreter="latex", FontSize=8.8, Color=oiBlue);
plot(axRatio, 45, 1/cosd(45), "o", MarkerSize=5.5, MarkerFaceColor=oiBlue, ...
    MarkerEdgeColor="w", HandleVisibility="off");
text(axRatio, 46.5, 1/cosd(45) - 0.08, "$+41.4\%\;(45^\circ)$", ...
    Interpreter="latex", FontSize=8.8, Color=oiBlue);

% Live moving tracker dot + vertical drop guide
hRatioGuide = plot(axRatio, [0, 0], [0.95, 1.0], ":", Color=oiVermillion, ...
    LineWidth=1.3, HandleVisibility="off");
hRatioDot = plot(axRatio, 0, 1.0, "o", MarkerSize=10, ...
    MarkerFaceColor=oiVermillion, MarkerEdgeColor="w", LineWidth=1.5, ...
    DisplayName="Live Drone State");
hRatioTxt = text(axRatio, 38.0, 2.28, "", Interpreter="latex", FontSize=9.2, ...
    Color=oiVermillion, HorizontalAlignment="center", ...
    BackgroundColor=[1, 1, 1, 0.90], EdgeColor=oiGrey, Margin=3);

xlabel(axRatio, "Pitch Angle $\theta\;[\mathrm{deg}]$", Interpreter="latex", FontSize=10.5);
ylabel(axRatio, "$T_{\mathrm{hover}}/W = 1/(\cos\phi\cos\theta)$", Interpreter="latex", FontSize=10.5);
title(axRatio, "(b) Live Hover Thrust Multiplier", Interpreter="latex", FontSize=11.5);
xlim(axRatio, [0, 62]);
ylim(axRatio, [0.92, 2.48]);
legend(axRatio, Location="northwest", Interpreter="latex", FontSize=8.2, Box="on");
set(axRatio, TickLabelInterpreter="latex", FontSize=9.5, Box="on");

%% 6. Tile 3 (Bottom-Right): Live Phase Portrait (z, v_z)
axPhase = nexttile(tl, 4);
hold(axPhase, "on");
grid(axPhase, "on");
axPhase.GridAlpha = 0.25;

% Background quiver vector field (Worked Ex. 1.1 nominal lift field)
[Zq, Vq] = meshgrid(linspace(0.5, 11.5, 13), linspace(-1.8, 2.6, 10));
dZq = Vq;
dVq = ((8.00 - p.W)/p.m)*ones(size(Vq));
nq = hypot(dZq/12, dVq/5);
nq(nq == 0) = 1;
quiver(axPhase, Zq, Vq, (dZq/12)./nq, (dVq/5)./nq, 0.48, ...
    Color=[0.78, 0.78, 0.78], LineWidth=0.8, HandleVisibility="off");

% Hover equilibrium manifold v_z = 0
yline(axPhase, 0, "--", Color=oiBlack, LineWidth=1.1, ...
    DisplayName="Hover Manifold ($v_z=0$)");

% Ghost full trajectory + live animated trail + live head marker
plot(axPhase, zHist, vzHist, ":", Color=[0.70, 0.70, 0.70], LineWidth=1.1, ...
    HandleVisibility="off");
hTrail1 = plot(axPhase, NaN, NaN, "-", Color=oiBlue, LineWidth=2.5, ...
    DisplayName="Phase 1: Lift-Off");
hTrail2 = plot(axPhase, NaN, NaN, "-", Color=oiOrange, LineWidth=2.5, ...
    DisplayName="Phase 2: Pitch $30^\circ$");
hTrail3 = plot(axPhase, NaN, NaN, "-", Color=oiPurple, LineWidth=2.5, ...
    DisplayName="Phase 3: Downdraft");
hPhaseHead = plot(axPhase, zHist(1), vzHist(1), "o", MarkerSize=9.5, ...
    MarkerFaceColor=oiVermillion, MarkerEdgeColor="w", LineWidth=1.4, ...
    HandleVisibility="off");

xlabel(axPhase, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=10.5);
ylabel(axPhase, "Vertical Velocity $v_z\;[\mathrm{m/s}]$", Interpreter="latex", FontSize=10.5);
title(axPhase, "(c) Live Phase Portrait $(z(t),\,v_z(t))$", Interpreter="latex", FontSize=11.5);
xlim(axPhase, [0, 12.0]);
ylim(axPhase, [-2.0, 2.8]);
legend(axPhase, Location="southwest", Interpreter="latex", FontSize=8.0, Box="on");
set(axPhase, TickLabelInterpreter="latex", FontSize=9.5, Box="on");

%% 7. Render Live Animation & Export 1080p MP4 (30 fps) + Preview GIF
vw = VideoWriter(mp4Path, "MPEG-4");
vw.FrameRate = fps;
vw.Quality = 95;
open(vw);

gifStride = 3; % 30 fps / 3 = 10 fps preview GIF
gifDelay = gifStride/fps;
isFirstGifFrame = true;

fprintf("Rendering %d frames at 1080p (%d fps) to:\n  MP4: %s\n  GIF: %s\n", ...
    numFrames, fps, mp4Path, gifPath);

try
    for k = 1:numFrames
        zk = zHist(k);
        vzk = vzHist(k);
        azk = azHist(k);
        Tk = THist(k);
        dzk = dzHist(k);
        thDeg = rad2deg(thetaHist(k));
        rk = ratioHist(k);
        Rmat = R_BI_hist(:, :, k);
        posI = [0; 0; zk];

        % Update master title banner
        sgHandle.String = sprintf( ...
            "Module 01 Live 3D Digital Twin $|$ %s $|$ $t = %.2f\\;\\mathrm{s}$", ...
            phaseLabels(k), tVec(k));

        % Transform X-frame arms, hub, nose, and 4 spinning rotors via R_BI
        tipsI = posI + Rmat*armTipsBody;
        set(hArm1, XData=[tipsI(1, 1), tipsI(1, 4)], ...
            YData=[tipsI(2, 1), tipsI(2, 4)], ZData=[tipsI(3, 1), tipsI(3, 4)]);
        set(hArm2, XData=[tipsI(1, 2), tipsI(1, 3)], ...
            YData=[tipsI(2, 2), tipsI(2, 3)], ZData=[tipsI(3, 2), tipsI(3, 3)]);

        hubI = posI + Rmat*hubBody;
        set(hHub, XData=hubI(1, :), YData=hubI(2, :), ZData=hubI(3, :));

        noseI = posI + Rmat*[0, 0.58; 0, 0; 0, 0];
        set(hNose, XData=noseI(1, :), YData=noseI(2, :), ZData=noseI(3, :));

        spinAng = 14*tVec(k);
        for r = 1:4
            discI = tipsI(:, r) + Rmat*discUnit;
            set(hRotors(r), XData=discI(1, :), YData=discI(2, :), ZData=discI(3, :));
            dirSign = 1 - 2*mod(r, 2);
            angR = dirSign*spinAng + r*pi/4;
            bladeBody = rotorRad*0.92*[-cos(angR), cos(angR); -sin(angR), sin(angR); 0, 0];
            bladeI = tipsI(:, r) + Rmat*bladeBody;
            set(hBlades(r), XData=bladeI(1, :), YData=bladeI(2, :), ZData=bladeI(3, :));
        end

        % Shadow drop line
        set(hDropLine, XData=[0, 0], YData=[0, 0], ZData=[0.02, zk]);

        % Force vectors in inertial frame
        TvecI = Rmat*[0; 0; Tk];
        TzVal = TvecI(3);

        set(hQuivT, XData=0, YData=0, ZData=zk, ...
            UData=fScale*TvecI(1), VData=fScale*TvecI(2), WData=fScale*TvecI(3));
        set(hQuivTz, XData=0, YData=0, ZData=zk, ...
            UData=0, VData=0, WData=fScale*TzVal);
        set(hQuivW, XData=0, YData=0, ZData=zk, ...
            UData=0, VData=0, WData=-fScale*p.W);
        % Horizontal projection guide from tip of T to tip of Tz
        set(hProjGuide, ...
            XData=[fScale*TvecI(1), 0], ...
            YData=[fScale*TvecI(2), 0], ...
            ZData=[zk + fScale*TzVal, zk + fScale*TzVal]);

        % Downdraft arrow (drawn slightly offset laterally so it never hides weight)
        if abs(dzk) > 1e-6
            set(hQuivDz, XData=0.42, YData=0, ZData=zk + 0.10, ...
                UData=0, VData=0, WData=3.0*fScale*dzk, Visible="on");
        else
            set(hQuivDz, XData=0.42, YData=0, ZData=zk, ...
                UData=0, VData=0, WData=0, Visible="off");
        end

        % Live 3D HUD telemetry box
        hHud3d.String = [ ...
            sprintf("$z = %.2f\\;\\mathrm{m},\\;v_z = %+.2f\\;\\mathrm{m/s}$", zk, vzk), ...
            sprintf("$a_z = %+.2f\\;\\mathrm{m/s^2},\\;\\theta = %.1f^\\circ$", azk, thDeg), ...
            sprintf("$T = %.2f\\;\\mathrm{N},\\;T_z = %.2f\\;\\mathrm{N}$", Tk, TzVal), ...
            sprintf("$W = %.2f\\;\\mathrm{N},\\;d_z = %+.2f\\;\\mathrm{N}$", p.W, dzk)];

        % Update Tile 2: Live Hover Thrust Ratio tracker
        set(hRatioDot, XData=thDeg, YData=rk);
        set(hRatioGuide, XData=[thDeg, thDeg], YData=[0.92, rk]);
        hRatioTxt.String = sprintf("$\\theta=%.1f^\\circ,\\;\\mathrm{ratio}=%.3f\\;(+%.1f\\%%)$", ...
            thDeg, rk, 100*(rk - 1));

        % Update Tile 3: Color-coded phase portrait trails & head marker
        i1 = tVec(1:k) < 2.2;
        i2 = (tVec(1:k) >= 2.2) & (tVec(1:k) < 6.2);
        i3 = tVec(1:k) >= 6.2;

        if any(i1)
            set(hTrail1, XData=zHist(i1), YData=vzHist(i1));
        end
        if any(i2)
            idx2 = find(i2);
            start2 = max(1, idx2(1) - 1);
            set(hTrail2, XData=zHist(start2:idx2(end)), YData=vzHist(start2:idx2(end)));
        end
        if any(i3)
            idx3 = find(i3);
            start3 = max(1, idx3(1) - 1);
            set(hTrail3, XData=zHist(start3:idx3(end)), YData=vzHist(start3:idx3(end)));
        end
        set(hPhaseHead, XData=zk, YData=vzk);

        % Refresh live MATLAB window so user watches animation in real time
        drawnow;

        % Capture razor-sharp native 1080p RGB frame (12 in * 160 dpi = 1920x1080)
        rgb1080 = print(fig, "-RGBImage", "-r160");
        if size(rgb1080, 1) ~= 1080 || size(rgb1080, 2) ~= 1920
            rgb1080 = imresize(rgb1080, [1080, 1920], "bicubic");
        end
        writeVideo(vw, rgb1080);

        % Write every 3rd frame (10 fps) to compact preview GIF
        if mod(k - 1, gifStride) == 0
            rgbGif = imresize(rgb1080, [540, 960], "bicubic");
            [idxImg, cmap] = rgb2ind(rgbGif, 256);
            if isFirstGifFrame
                imwrite(idxImg, cmap, gifPath, "gif", LoopCount=inf, DelayTime=gifDelay);
                isFirstGifFrame = false;
            else
                imwrite(idxImg, cmap, gifPath, "gif", WriteMode="append", DelayTime=gifDelay);
            end
        end
    end
catch ME
    close(vw);
    rethrow(ME);
end

close(vw);

mp4Info = dir(mp4Path);
gifInfo = dir(gifPath);
fprintf("Export complete (figure left open for live inspection):\n");
fprintf("  MP4: %s (%.2f MB, 1920x1080, %d fps, %.1f s)\n", ...
    mp4Path, mp4Info.bytes/1e6, fps, durationSec);
fprintf("  GIF: %s (%.2f MB, 960x540, %.0f fps)\n", ...
    gifPath, gifInfo.bytes/1e6, fps/gifStride);

%% Local Helper Functions
function [T, d_z, phi, theta, psi, label] = flightProfile(t)
%FLIGHTPROFILE Smooth 10-second 3-phase vertical + tilt + downdraft sequence.
phi = 0;
psi = 0;

if t < 2.2
    % Phase 1: Level lift-off (Worked Ex. 1.1: T = 8.00 N)
    T = 8.00;
    d_z = 0.0;
    theta = 0.0;
    label = "Phase 1: Level Lift-Off ($T=8.00\;\mathrm{N}$)";
elseif t < 6.2
    % Phase 2: Smooth pitch forward to 30 deg showing thrust vector tilting
    T = 8.00;
    d_z = 0.0;
    s = smoothStep01((t - 2.2)/1.2);
    theta = deg2rad(30.0)*s;
    label = "Phase 2: Pitch Forward ($\theta \to 30^\circ$, Thrust Tilt)";
else
    % Phase 3: Strong downdraft (d_z = -0.45 N, T = 7.80 N) + recovery to level
    T = 7.80;
    d_z = -0.45;
    sBack = smoothStep01((t - 7.2)/1.0);
    theta = deg2rad(30.0)*(1 - sBack);
    label = "Phase 3: Downdraft Disturbance ($d_z=-0.45\;\mathrm{N}$)";
end
end

function s = smoothStep01(u)
%SMOOTHSTEP01 Quintic minimum-jerk interpolation from 0 to 1.
uClamped = min(max(u, 0), 1);
s = uClamped^3*(10 - 15*uClamped + 6*uClamped^2);
end
