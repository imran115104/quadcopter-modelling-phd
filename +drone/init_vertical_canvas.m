function [fig, layout] = init_vertical_canvas(opts)
%INIT_VERTICAL_CANVAS Create a 9:16 (1080x1920) Reels/TikTok safe-zone canvas.
%   [FIG, LAYOUT] = DRONE.INIT_VERTICAL_CANVAS() initializes a crisp 9:16
%   portrait figure sized cleanly for desktop live preview and 1080x1920
%   video export, returning normalized safe-zone bounding boxes that stay
%   clear of TikTok/Reels/Shorts top status bars (top 11%), bottom caption
%   overlays (bottom 18%), and right-side social action icons (right 12%).
%
%   [FIG, LAYOUT] = DRONE.INIT_VERTICAL_CANVAS(Name=Value) supports:
%       Name            - Figure window title (default: "Vertical 9:16 Preview")
%       BackgroundColor - RGB canvas background (default: [1, 1, 1])
%       Visible         - "on" (default) or "off"
%       TargetHeightPx  - On-screen preview window height [px] (default: 880)

arguments
    opts.Name (1,1) string = "Vertical 9:16 Preview"
    opts.BackgroundColor (1,3) double {mustBeBetween(opts.BackgroundColor, 0, 1)} = [1, 1, 1]
    opts.Visible (1,1) string {mustBeMember(opts.Visible, ["on", "off"])} = "on"
    opts.TargetHeightPx (1,1) double {mustBePositive} = 880
end

scr = get(groot, "ScreenSize");
maxH = max(560, round(0.86*scr(4)));
winH = min(round(opts.TargetHeightPx), maxH);
winW = round(winH*9/16);
winX = max(30, round((scr(3) - winW)/2));
winY = max(40, round((scr(4) - winH)/2));

fig = figure( ...
    Name=opts.Name, ...
    Color=opts.BackgroundColor, ...
    Visible=opts.Visible, ...
    Units="pixels", ...
    Position=[winX, winY, winW, winH]);

% Normalized Reels/TikTok/Shorts safe-zone geometry:
%   Unsafe top:    y in [0.89, 1.00] (status bar / camera notch)
%   Unsafe bottom: y in [0.00, 0.17] (captions / audio bar)
%   Unsafe right:  x in [0.88, 1.00] on lower half (like/comment/share icons)
cardW = 0.278;
cardGap = 0.021;
x0 = 0.045;

layout = struct( ...
    "target_width", 1080, ...
    "target_height", 1920, ...
    "safe_box",  [0.045, 0.175, 0.855, 0.715], ...
    "hook_box",  [0.045, 0.805, 0.910, 0.085], ...
    "kpi_boxes", [ ...
        x0,                      0.720, cardW, 0.072; ...
        x0 + cardW + cardGap,    0.720, cardW, 0.072; ...
        x0 + 2*(cardW + cardGap), 0.720, cardW, 0.072], ...
    "ax3d_pos",  [0.080, 0.440, 0.815, 0.265], ...
    "axplot_pos", [0.135, 0.225, 0.745, 0.192], ...
    "badge_box", [0.045, 0.142, 0.835, 0.034]);
end
