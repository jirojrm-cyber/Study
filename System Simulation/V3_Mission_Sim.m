%% V3 MISSION SIMULATION - 3D Reusable Booster Return-to-Launch-Site Landing
% =========================================================================
%  Redesign of V2_Sim.m in the style of NASA / commercial launch-provider
%  flight software:
%
%   1. MISSION CONFIGURATION   all inputs in one place (struct cfg / env)
%   2. LAUNCH COMMIT CRITERIA  GO / NO-GO poll before launch (weather,
%                              vehicle, guidance); a NO-GO scrubs the launch
%   3. FLIGHT (simulateFlight) phase-based flight software with separate
%                              Guidance, Navigation and Control (GNC):
%        ASCENT          full thrust, pitch-over toward the landing zone,
%                        closed-loop azimuth steering on the predicted
%                        impact point (IIP), MECO when the IIP reaches the pad
%        COAST / FLIP    engine off, vehicle turns retrograde
%        LANDING BURN    ignition timed by a "hoverslam" margin, then
%                        Apollo-heritage E-guidance (zero-effort-miss /
%                        zero-effort-velocity) steers to a point above the pad
%        TERMINAL        constant-rate vertical descent, drift nulling
%        TOUCHDOWN/SAFED engine cut-off, vehicle safed
%   4. POST-FLIGHT REPORT      event timeline, landing report, outcome class
%   5. VISUALISATION           3D replay with mission-control telemetry HUD
%   6. MISSION DASHBOARD       dark-theme engineering plots
%
%  Physics: 3-DOF translation + rate-limited thrust-vector attitude,
%  propellant consumption (Isp), throttle limits, quadratic drag on the
%  air-relative velocity, wind profile with altitude and Gauss-Markov gusts,
%  noisy navigation sensors with a simple alpha-beta filter.
%
%  Coordinates: x = downrange, y = crossrange, z = up.  Pad at the origin,
%  landing zone (LZ) at (target_x, target_y).
%  The vehicle, names and colours are original; no real vehicle is modelled.
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. MISSION CONFIGURATION
%% ========================================================================
% ---- Mission ----
cfg.missionName   = 'HOPPER-3 RTLS DEMO';
cfg.target        = [100; 0];      % m   landing zone centre (x, y)
cfg.countdown     = 5;             % s   terminal count shown before lift-off

% ---- Vehicle ----
cfg.mDry          = 1.00;          % kg  dry mass
cfg.mProp0        = 0.45;          % kg  loaded propellant
cfg.propReserve   = 0.15;          % kg  propellant that must remain at MECO
cfg.Tmax          = 30;            % N   main engine thrust at 100 %
cfg.thrMin        = 0.30;          % -   minimum throttle (deep throttle)
cfg.Isp           = 200;           % s   specific impulse
cfg.L             = 3.6;           % m   vehicle length (CG at L/2 when standing)
cfg.CdA           = [0.055; 0.055; 0.0125];  % m^2 drag area x, y, z
cfg.rateMax       = deg2rad(45);   % rad/s max attitude rate (TVC + RCS)
cfg.tiltMaxBurn   = deg2rad(25);   % rad max tilt during powered descent

% ---- Guidance ----
cfg.tKick         = 0.6;           % s   vertical rise before pitch-over
cfg.pitchKick     = deg2rad(18);   % rad ascent pitch angle from vertical
cfg.kCross        = 1.5;           % -   crossrange steering gain on the IIP
cfg.hApexMin      = 60;            % m   minimum apogee before MECO is allowed
cfg.ignMargin     = 0.75;          % -   landing burn planned at 75 % thrust
cfg.hTerm         = 6;             % m   start of terminal descent
cfg.vTouch        = 1.0;           % m/s commanded touchdown descent rate
cfg.kVelTerm      = [1.2; 1.2; 2.0];  % terminal velocity gains
cfg.kPosTerm      = 0.4;           % terminal horizontal position gain

% ---- Navigation (GPS + IMU blended by an alpha-beta filter) ----
cfg.navPosSigma   = 0.30;          % m   position measurement noise
cfg.navVelSigma   = 0.10;          % m/s velocity measurement noise
cfg.navAlpha      = 0.20;          % -   position filter gain
cfg.navBeta       = 0.30;          % -   velocity filter gain

% ---- Simulation ----
cfg.dt            = 0.01;          % s
cfg.Tend          = 45;            % s   max flight time
cfg.tSafe         = 3;             % s   time shown after touchdown
cfg.seed          = 1;             % random seed (gusts, sensors)

% ---- Environment (weather for this launch) ----
env.wind          = [0; 3; 0];     % m/s mean wind at 10 m (x, y, z); +y = toward +y
env.shearExp      = 0.14;          % -   power-law wind profile exponent
env.gustSigma     = 1.0;           % m/s gust strength
env.gustTau       = 2.0;           % s   gust correlation time
env.rho           = 1.225;         % kg/m^3
env.g             = 9.81;          % m/s^2
env.thrustErr     = 0.0;           % -   engine thrust error (e.g. 0.03 = +3 %)

% ---- Launch Commit Criteria (LCC) ----
lcc.maxWind       = 6.0;           % m/s max mean ground wind
lcc.maxGust       = 2.5;           % m/s max gust strength
lcc.minTW         = 1.5;           % -   min thrust-to-weight at lift-off
lcc.maxRange      = 150;           % m   max distance to the landing zone

% ---- Landing success criteria ----
crit.padRadius    = 5;             % m   landing zone radius
crit.maxVz        = 2.0;           % m/s max vertical touchdown speed
crit.maxVh        = 1.5;           % m/s max horizontal touchdown speed
crit.maxTilt      = 10;            % deg max tilt at touchdown

% ---- Display ----
disp_.camMode     = 'follow';      % 'follow' or 'wide'
disp_.speed       = 1;             % replay speed (1 = real time)

%% ========================================================================
%  2. LAUNCH COMMIT CRITERIA - GO / NO-GO POLL
%% ========================================================================
g0 = 9.80665;
TW = cfg.Tmax*(1+env.thrustErr) / ((cfg.mDry+cfg.mProp0)*env.g);
windNow = hypot(env.wind(1), env.wind(2));
rangeLZ = norm(cfg.target);
poll = { ...
    'WEATHER   (ground wind)',  windNow <= lcc.maxWind,  sprintf('%.1f m/s (limit %.1f)', windNow, lcc.maxWind);
    'WEATHER   (gusts)',        env.gustSigma <= lcc.maxGust, sprintf('%.1f m/s (limit %.1f)', env.gustSigma, lcc.maxGust);
    'PROPULSION (T/W)',         TW >= lcc.minTW,         sprintf('%.2f (min %.2f)', TW, lcc.minTW);
    'PROPELLANT (load)',        cfg.mProp0 > cfg.propReserve, sprintf('%.2f kg loaded', cfg.mProp0);
    'GNC       (LZ in range)',  rangeLZ <= lcc.maxRange, sprintf('%.0f m (max %.0f)', rangeLZ, lcc.maxRange)};

fprintf('==============================================================\n');
fprintf('  %s  -  LAUNCH DIRECTOR POLL\n', cfg.missionName);
fprintf('==============================================================\n');
allGo = true;
for k = 1:size(poll,1)
    if poll{k,2}, st = 'GO'; else, st = 'NO-GO'; allGo = false; end
    fprintf('  %-26s %-6s %s\n', poll{k,1}, st, poll{k,3});
end
if ~allGo
    fprintf('--------------------------------------------------------------\n');
    fprintf('  LAUNCH SCRUBBED: one or more commit criteria violated.\n');
    fprintf('  Change the weather (env.wind / env.gustSigma) or vehicle and retry.\n');
    return;
end
fprintf('  ---> ALL STATIONS GO. Proceeding with terminal count.\n\n');

%% ========================================================================
%  3. FLIGHT
%% ========================================================================
F = simulateFlight(cfg, env);

%% ========================================================================
%  4. POST-FLIGHT REPORT
%% ========================================================================
[outcome, rep] = classifyLanding(F, cfg, crit);

fprintf('EVENT TIMELINE\n');
for k = 1:numel(F.evT)
    fprintf('  %s   %s\n', fmtT(F.evT(k)), F.evName{k});
end
fprintf('\nLANDING REPORT\n');
if F.landed
    fprintf('  Touchdown at          %s\n', fmtT(F.tTD));
    fprintf('  Position              (%.2f, %.2f) m\n', F.rTD(1), F.rTD(2));
    fprintf('  Miss distance         %.2f m   (pad radius %.1f m)\n', rep.miss, crit.padRadius);
    fprintf('  Vertical speed        %.2f m/s (limit %.1f)\n', rep.vz, crit.maxVz);
    fprintf('  Horizontal speed      %.2f m/s (limit %.1f)\n', rep.vh, crit.maxVh);
    fprintf('  Tilt                  %.1f deg (limit %.0f)\n', rep.tilt, crit.maxTilt);
    fprintf('  Propellant remaining  %.3f kg (%.0f %%)\n', F.mpTD, 100*F.mpTD/cfg.mProp0);
end
fprintf('  Max altitude          %.1f m\n', max(F.r(3,:)) - cfg.L/2);
fprintf('  Max speed             %.1f m/s\n', max(vecnorm(F.v)));
fprintf('\n  MISSION RESULT:  %s\n', outcome);
fprintf('==============================================================\n');

%% ========================================================================
%  5. 3D REPLAY WITH MISSION-CONTROL HUD
%% ========================================================================
N  = numel(F.t);
L  = cfg.L;
tx = cfg.target(1); ty = cfg.target(2);
skyCol = [0.08 0.10 0.18];

fig = figure('Color',skyCol,'Position',[60 50 1300 740],'Name',cfg.missionName);
ax  = axes('Parent',fig,'Position',[0.01 0.02 0.74 0.96],'Color',skyCol);
hold(ax,'on'); axis(ax,'equal'); axis(ax,'off');
zTop = max(80, 1.15*max(F.r(3,:)));
xlim(ax,[-150 300]); ylim(ax,[-160 220]); zlim(ax,[-1 zTop+60]);
set(ax,'Projection','perspective');

% Ground: coastal launch site (land on the left, sea beyond x = 220 m)
patch(ax,'Vertices',[-400 -400 0; 220 -400 0; 220 400 0; -400 400 0], ...
    'Faces',[1 2 3 4],'FaceColor',[0.22 0.24 0.22],'EdgeColor','none');
patch(ax,'Vertices',[220 -400 -0.05; 700 -400 -0.05; 700 400 -0.05; 220 400 -0.05], ...
    'Faces',[1 2 3 4],'FaceColor',[0.06 0.16 0.28],'EdgeColor','none');
% access road from pad to LZ
patch(ax,'Vertices',[0 -2 0.02; tx -2 0.02; tx 2 0.02; 0 2 0.02], ...
    'Faces',[1 2 3 4],'FaceColor',[0.32 0.33 0.34],'EdgeColor','none');

% Launch pad and tower
[Vb,Fb] = boxMesh(-8,8,-8,8,0,0.3);
patch(ax,'Vertices',Vb,'Faces',Fb,'FaceColor',[0.55 0.55 0.57],'EdgeColor','none');
[Vb,Fb] = boxMesh(-6,-5,-0.6,0.6,0,14);
patch(ax,'Vertices',Vb,'Faces',Fb,'FaceColor',[0.75 0.30 0.15],'EdgeColor','none');
text(ax,0,-14,0.4,'PAD','Color',[0.9 0.9 0.9],'FontName','Courier New', ...
    'HorizontalAlignment','center','FontWeight','bold');

% Landing zone: concrete circle, yellow ring, cross mark, pad-radius ring
[Vd,Fd] = diskMesh(14,64,0.03,tx,ty);
patch(ax,'Vertices',Vd,'Faces',Fd,'FaceColor',[0.62 0.62 0.60],'EdgeColor','none');
ca = linspace(0,2*pi,120);
plot3(ax,tx+12*cos(ca),ty+12*sin(ca),0.06*ones(size(ca)),'Color',[1 0.82 0.15],'LineWidth',3);
plot3(ax,tx+crit.padRadius*cos(ca),ty+crit.padRadius*sin(ca),0.07*ones(size(ca)), ...
    '--','Color',[1 1 1],'LineWidth',1.2);
plot3(ax,[tx-7 tx+7],[ty ty],[0.07 0.07],'Color',[1 0.82 0.15],'LineWidth',4);
plot3(ax,[tx tx],[ty-7 ty+7],[0.07 0.07],'Color',[1 0.82 0.15],'LineWidth',4);
text(ax,tx,ty-20,0.4,'LZ-A','Color',[1 0.82 0.15],'FontName','Courier New', ...
    'HorizontalAlignment','center','FontWeight','bold');

% Stars (visual only)
sSeed = rng; rng(11);
nS = 250;
plot3(ax,-300+900*rand(nS,1),250+30*rand(nS,1),20+200*rand(nS,1),'.', ...
    'Color',[0.85 0.88 1],'MarkerSize',4);
rng(sSeed);

% ---- Vehicle meshes (local frame: +z along the vehicle axis, CG at origin) ----
rb   = 0.25; nSeg = 28; zBot = -L/2; zTopB = 2.4;
parts = struct('V',{},'F',{},'col',{},'light',{});
[V,Fm] = revolveMesh([zBot zBot+0.3 zTopB],[rb rb rb],nSeg);          parts(end+1) = mkPart(V,Fm,[0.96 0.96 0.95],'gouraud');
[V,Fm] = revolveMesh([1.55 1.6 2.05 2.1],[rb+0.005 rb+0.012 rb+0.012 rb+0.005],nSeg); parts(end+1) = mkPart(V,Fm,[0.06 0.06 0.07],'gouraud'); % interstage band
sN = linspace(0,1,16);
[V,Fm] = revolveMesh(zTopB+1.4*sN, rb*(1-sN.^2).^0.8, nSeg);          parts(end+1) = mkPart(V,Fm,[0.96 0.96 0.95],'gouraud');
[V,Fm] = revolveMesh([zBot zBot+0.12 zBot+0.34],[rb+0.03 rb+0.03 rb],nSeg); parts(end+1) = mkPart(V,Fm,[0.18 0.19 0.22],'gouraud'); % engine skirt
for k = 0:3                                                           % grid fins
    a = k*pi/2 + pi/4;
    [V,Fm] = boxMesh(rb, rb+0.28, -0.12, 0.12, 2.0, 2.06);
    Rz = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
    parts(end+1) = mkPart((Rz*V')',Fm,[0.30 0.31 0.34],'flat');       %#ok<SAGROW>
end
hPart = gobjects(1,numel(parts));
for k = 1:numel(parts)
    hPart(k) = patch(ax,'Vertices',parts(k).V,'Faces',parts(k).F,'FaceColor',parts(k).col, ...
        'EdgeColor','none','FaceLighting',parts(k).light);
end
[Vfl,Ffl] = coneMesh(0.26,1.0,16);
hFlame = patch(ax,'Vertices',Vfl,'Faces',Ffl,'FaceColor',[1.0 0.60 0.15],'EdgeColor','none', ...
    'FaceAlpha',0.9,'FaceLighting','none','Visible','off');
[Vfc,Ffc] = coneMesh(0.12,1.0,12);
hCore  = patch(ax,'Vertices',Vfc,'Faces',Ffc,'FaceColor',[0.75 0.85 1.0],'EdgeColor','none', ...
    'FaceAlpha',0.95,'FaceLighting','none','Visible','off');

% Landing legs (deploy during the landing burn)
legAng = (0:3)*pi/2;
hLeg = gobjects(1,4);
for k = 1:4
    hLeg(k) = plot3(ax,[0 0],[0 0],[0 0],'-','Color',[0.10 0.10 0.12],'LineWidth',3.5);
end
trail = animatedline(ax,'Color',[0.35 0.85 1.0],'LineWidth',1.4);
light('Parent',ax,'Position',[-150 -200 200],'Style','local');
light('Parent',ax,'Position',[200 150 80],'Style','local','Color',[0.35 0.35 0.45]);

% Mission-control HUD
hud = annotation(fig,'textbox',[0.765 0.05 0.225 0.90],'FontName','Courier New', ...
    'FontSize',10,'Color',[0.55 1.0 0.65],'BackgroundColor',[0.02 0.03 0.05], ...
    'EdgeColor',[0.25 0.6 0.35],'Interpreter','none');

% Camera
camup(ax,[0 0 1]);
if strcmp(disp_.camMode,'wide')
    campos(ax,[60 -260 90]); camtarget(ax,[60 0 40]); camva(ax,36); rotate3d(ax,'on');
else
    camva(ax,28);
end
camPos = [-40 -70 18]; camTgt = [0 0 5];

% Replay loop (terminal count first, then real-time playback)
legOut = 0;
tic;
while true
    tw = toc*disp_.speed;
    if tw < cfg.countdown
        i = 1; tShow = tw - cfg.countdown; phaseShow = 'TERMINAL COUNT';
    else
        i = floor((tw - cfg.countdown)/cfg.dt) + 1;
        if i > N, break; end
        tShow = F.t(i); phaseShow = F.phase{i};
    end

    c = F.r(:,i)'; R = axisToR(F.b(:,i));
    for k = 1:numel(parts)
        set(hPart(k),'Vertices',xform(parts(k).V,R,c));
    end

    % engine plume scaled by throttle
    if F.thr(i) > 0
        len = (0.8 + 2.2*F.thr(i))*(0.9 + 0.2*rand);
        Vf = Vfl; Vf(:,3) = Vf(:,3)*len + zBot;
        Vc = Vfc; Vc(:,3) = Vc(:,3)*0.5*len + zBot;
        set(hFlame,'Vertices',xform(Vf,R,c),'Visible','on');
        set(hCore, 'Vertices',xform(Vc,R,c),'Visible','on');
    else
        set(hFlame,'Visible','off'); set(hCore,'Visible','off');
    end

    % legs deploy once the landing burn starts
    if any(strcmp(phaseShow,{'LANDING BURN','TERMINAL DESCENT','TOUCHDOWN / SAFED'}))
        legOut = min(1, legOut + 0.06);
    end
    for k = 1:4
        a = legAng(k);
        pA = [rb*cos(a) rb*sin(a) -0.9];
        rT = (rb+0.02) + legOut*(1.3-(rb+0.02));
        pT = [rT*cos(a) rT*sin(a) zBot];
        W2 = xform([pA; pT],R,c);
        set(hLeg(k),'XData',W2(:,1),'YData',W2(:,2),'ZData',W2(:,3));
    end
    if tw >= cfg.countdown, addpoints(trail,c(1),c(2),c(3)); end

    if strcmp(disp_.camMode,'follow')
        camTgt = camTgt + 0.15*(c - camTgt);
        back = 32 + 0.25*c(3);
        camPos = camPos + 0.10*([c(1)-back, c(2)-60-0.35*c(3), max(8,0.25*c(3))+6] - camPos);
        campos(ax,camPos); camtarget(ax,camTgt);
    end

    % HUD text
    v  = F.v(:,i); h = F.r(3,i) - L/2;
    tilt = acosd(max(-1,min(1,F.b(3,i))));
    miss = hypot(tx - F.r(1,i), ty - F.r(2,i));
    hudTxt = { ...
        cfg.missionName
        '------------------------------'
        sprintf('%s', fmtT(tShow))
        sprintf('PHASE  %s', phaseShow)
        '------------------------------'
        sprintf('ALTITUDE   %8.1f m', h)
        sprintf('SPEED      %8.1f km/h', 3.6*norm(v))
        sprintf('V-SPEED    %8.2f m/s', v(3))
        sprintf('DOWNRANGE  %8.1f m', F.r(1,i))
        sprintf('CROSSRANGE %8.1f m', F.r(2,i))
        sprintf('TO LZ      %8.1f m', miss)
        '------------------------------'
        sprintf('THROTTLE   %8.0f %%', 100*F.thr(i))
        sprintf('PROPELLANT %8.0f %%', 100*F.mp(i)/cfg.mProp0)
        sprintf('TILT       %8.1f deg', tilt)
        sprintf('WIND x/y   %4.1f / %4.1f', F.w(1,i), F.w(2,i))
        '------------------------------'
        'EVENTS'};
    for k = 1:numel(F.evT)
        if F.evT(k) <= tShow
            hudTxt{end+1} = sprintf('%s %s', fmtT(F.evT(k)), F.evName{k}); %#ok<SAGROW>
        end
    end
    if i == N && tw >= cfg.countdown
        hudTxt{end+1} = '------------------------------'; hudTxt{end+1} = outcome;
    end
    set(hud,'String',hudTxt);
    title(ax,sprintf('%s   %s   %s',cfg.missionName,fmtT(tShow),phaseShow), ...
        'Color',[0.9 0.95 1],'FontName','Courier New');
    drawnow;
end
title(ax,sprintf('%s   %s',cfg.missionName,outcome),'Color',[0.9 0.95 1],'FontName','Courier New');

%% ========================================================================
%  6. MISSION DASHBOARD (engineering plots)
%% ========================================================================
bg = [0.06 0.07 0.10]; fg = [0.85 0.88 0.92]; gc = [0.35 0.38 0.45];
f2 = figure('Color',bg,'Position',[80 80 1350 760],'Name','Mission dashboard');
phList = {'ASCENT','COAST / FLIP','LANDING BURN','TERMINAL DESCENT','TOUCHDOWN / SAFED'};
phCol  = [0.20 0.45 0.90; 0.45 0.45 0.50; 0.95 0.55 0.15; 0.85 0.25 0.25; 0.25 0.70 0.35];

ttl = {'Altitude (m)','Speed (m/s)','Throttle (%)','Propellant (kg)','Tilt (deg)','Ground track'};
for s = 1:6
    axs(s) = subplot(2,3,s,'Parent',f2); %#ok<SAGROW>
    set(axs(s),'Color',[0.10 0.11 0.15],'XColor',fg,'YColor',fg,'GridColor',gc);
    hold(axs(s),'on'); grid(axs(s),'on'); title(axs(s),ttl{s},'Color',fg);
end
tilt = acosd(max(-1,min(1,F.b(3,:))));
series = {F.r(3,:)-L/2, vecnorm(F.v), 100*F.thr, F.mp, tilt};
for s = 1:5
    yl = [min(series{s}) max(series{s})]; if diff(yl) == 0, yl = yl + [-1 1]; end
    for p = 1:numel(phList)                       % shade each flight phase
        idx = find(strcmp(F.phase, phList{p}));
        if ~isempty(idx)
            patch(axs(s),[F.t(idx(1)) F.t(idx(end)) F.t(idx(end)) F.t(idx(1))], ...
                [yl(1) yl(1) yl(2) yl(2)], phCol(p,:),'FaceAlpha',0.15,'EdgeColor','none');
        end
    end
    plot(axs(s),F.t,series{s},'Color',[0.45 0.85 1.0],'LineWidth',1.6);
    xlabel(axs(s),'Time (s)','Color',fg);
end
yline(axs(5),crit.maxTilt,'--','Color',[1 0.4 0.4]);
plot(axs(6),F.r(1,:),F.r(2,:),'Color',[0.45 0.85 1.0],'LineWidth',1.6);
plot(axs(6),tx+crit.padRadius*cos(ca),ty+crit.padRadius*sin(ca),'--','Color',[1 0.82 0.15],'LineWidth',1.5);
plot(axs(6),tx,ty,'+','Color',[1 0.82 0.15],'MarkerSize',12,'LineWidth',2);
plot(axs(6),0,0,'s','Color',fg,'MarkerSize',8);
axis(axs(6),'equal'); xlabel(axs(6),'Downrange x (m)','Color',fg); ylabel(axs(6),'Crossrange y (m)','Color',fg);
for p = 1:numel(phList)                            % phase legend
    hLg(p) = plot(axs(1),NaN,NaN,'s','MarkerFaceColor',phCol(p,:),'MarkerEdgeColor','none','MarkerSize',9); %#ok<SAGROW>
end
legend(axs(1),hLg,phList,'TextColor',fg,'Color',[0.10 0.11 0.15],'EdgeColor',gc,'Location','northeast');
sgtitle(f2,sprintf('%s  -  %s',cfg.missionName,outcome),'Color',fg,'FontName','Courier New','FontWeight','bold');

%% ========================================================================
%  LOCAL FUNCTIONS
%% ========================================================================

function F = simulateFlight(cfg, env)
% Phase-based flight software. Returns time histories and an event log.
% Can be called in a loop for Monte Carlo studies: F = simulateFlight(cfg, env).
    rng(cfg.seed);
    g0 = 9.80665; g = env.g; G = [0; 0; -g];
    dt = cfg.dt; zg = cfg.L/2;
    Tmax = cfg.Tmax*(1 + env.thrustErr);
    tgt  = [cfg.target; zg];

    r = [0; 0; zg]; v = [0; 0; 0]; mp = cfg.mProp0;
    b = [0; 0; 1];                      % vehicle axis (thrust direction)
    rh = r; vh = v;                     % navigation estimate
    gust = [0; 0]; dec = exp(-dt/env.gustTau); kick = sqrt(1 - dec^2);
    phase = 'ASCENT'; tgo = 1; xi = [0; 0]; apex = 0;
    landed = false; tTD = NaN; rTD = NaN(3,1); vTD = NaN(3,1); bTD = NaN(3,1); mpTD = NaN;
    evT = 0; evName = {'LIFT-OFF'};

    nMax = round((cfg.Tend + cfg.tSafe)/dt) + 1;
    T_ = zeros(1,nMax); R_ = zeros(3,nMax); V_ = zeros(3,nMax); B_ = zeros(3,nMax);
    TH_ = zeros(1,nMax); MP_ = zeros(1,nMax); W_ = zeros(3,nMax); PH_ = cell(1,nMax);
    n = 0; t = 0; tStop = cfg.Tend;

    while t <= tStop
        n = n + 1;
        m = cfg.mDry + mp;

        % ---------------- ENVIRONMENT ----------------
        h = max(r(3) - zg, 0);
        prof = (max(h,1)/10)^env.shearExp;           % wind grows with height
        w = [env.wind(1)*prof + gust(1); env.wind(2)*prof + gust(2); env.wind(3)];
        gust = gust*dec + env.gustSigma*kick*randn(2,1);
        rel = v - w;
        D = -0.5*env.rho*cfg.CdA.*rel.*abs(rel);      % drag on air-relative velocity

        % ---------------- NAVIGATION ----------------
        zr = r + cfg.navPosSigma*randn(3,1);
        zv = v + cfg.navVelSigma*randn(3,1);
        rh = rh + vh*dt;
        rh = rh + cfg.navAlpha*(zr - rh);
        vh = vh + cfg.navBeta*(zv - vh);
        hh = rh(3) - zg;

        % ---------------- GUIDANCE ----------------
        thr = 0; bcmd = b; Tvec = [];
        switch phase
            case 'ASCENT'
                thr = 1;
                d = tgt(1:2) - rh(1:2); dist = norm(d) + 1e-9; dirxy = d/dist;
                if mod(n,5) == 1
                    [xi, apex] = impactPoint(rh, vh, w, m, cfg, env);   % onboard IIP
                end
                if t > cfg.tKick
                    perp = [-dirxy(2); dirxy(1)];
                    ecr  = dot(xi - tgt(1:2), perp);                  % crossrange IIP error
                    hdir = dirxy - cfg.kCross*ecr/dist*perp; hdir = hdir/norm(hdir);
                    bcmd = [sin(cfg.pitchKick)*hdir; cos(cfg.pitchKick)];
                    if dot(xi - rh(1:2), dirxy) >= dist && apex >= cfg.hApexMin
                        phase = 'COAST / FLIP'; evT(end+1) = t; evName{end+1} = 'MECO (IIP on LZ)'; %#ok<AGROW>
                    end
                else
                    bcmd = [0; 0; 1];
                end
                if mp <= cfg.propReserve
                    phase = 'COAST / FLIP'; evT(end+1) = t; evName{end+1} = 'MECO (propellant reserve)'; %#ok<AGROW>
                end

            case 'COAST / FLIP'
                sp = norm(vh);
                if sp > 1 && vh(3) < 0
                    bcmd = limitTilt(-vh/sp, cfg.tiltMaxBurn);          % retrograde
                else
                    bcmd = [0; 0; 1];
                end
                if vh(3) < 0
                    aN = cfg.ignMargin*Tmax/m - g;                      % planned net decel
                    vz = -vh(3);
                    distBurn = (vz^2 - cfg.vTouch^2)/(2*aN);
                    if hh <= distBurn + cfg.hTerm
                        phase = 'LANDING BURN';
                        tgo = (vz - cfg.vTouch)/aN;
                        evT(end+1) = t; evName{end+1} = 'LANDING BURN START'; %#ok<AGROW>
                        dvNeed = norm(vh) + g*tgo;
                        mpNeed = m*(1 - exp(-dvNeed/(cfg.Isp*g0)));
                        if mpNeed > mp
                            evT(end+1) = t; evName{end+1} = 'WARNING: LOW PROPELLANT'; %#ok<AGROW>
                        end
                    end
                end

            case 'LANDING BURN'
                % E-guidance: zero-effort-miss / zero-effort-velocity
                rf = tgt + [0; 0; cfg.hTerm]; vf = [0; 0; -cfg.vTouch];
                tgo  = max(tgo - dt, 0.3);
                ZEM  = rf - (rh + vh*tgo + 0.5*G*tgo^2);
                ZEV  = vf - (vh + G*tgo);
                u    = 6*ZEM/tgo^2 - 2*ZEV/tgo;          % commanded non-gravity accel
                Tvec = m*u - D;
                if hh < cfg.hTerm
                    phase = 'TERMINAL DESCENT'; evT(end+1) = t; evName{end+1} = 'TERMINAL DESCENT'; %#ok<AGROW>
                end

            case 'TERMINAL DESCENT'
                vdes = [0; 0; -cfg.vTouch];
                u = cfg.kVelTerm.*(vdes - vh) + [cfg.kPosTerm*(tgt(1:2) - rh(1:2)); 0] - G;
                Tvec = m*u - D;

            case 'TOUCHDOWN / SAFED'
                thr = 0; bcmd = b;
        end

        % ---------------- CONTROL (thrust allocation) ----------------
        if ~isempty(Tvec)
            if Tvec(3) <= 0.2*m*g
                thr = 0; bcmd = [0; 0; 1];               % coast instead of pushing down
            else
                th = hypot(Tvec(1), Tvec(2)); lim = Tvec(3)*tan(cfg.tiltMaxBurn);
                if th > lim, Tvec(1:2) = Tvec(1:2)*lim/th; end   % vertical priority
                Tm = norm(Tvec); bcmd = Tvec/Tm;
                thr = min(max(Tm/Tmax, cfg.thrMin), 1);
            end
        end
        if mp <= 0, thr = 0; end

        % attitude: rate-limited slew of the thrust axis toward the command
        ang = acos(max(-1, min(1, dot(b, bcmd))));
        if ang > 1e-6
            s = min(1, cfg.rateMax*dt/ang);
            b = (1 - s)*b + s*bcmd; b = b/norm(b);
        end

        % ---------------- LOG ----------------
        T_(n) = t; R_(:,n) = r; V_(:,n) = v; B_(:,n) = b;
        TH_(n) = thr; MP_(n) = mp; W_(:,n) = w; PH_{n} = phase;

        % ---------------- DYNAMICS ----------------
        if strcmp(phase,'TOUCHDOWN / SAFED')
            v = [0; 0; 0];                                % vehicle on its legs
        else
            T = Tmax*thr;
            mp = max(mp - T/(cfg.Isp*g0)*dt, 0);
            a = (T*b + D)/m + G;
            v = v + a*dt;                                 % semi-implicit Euler
            r = r + v*dt;
            if r(3) <= zg && ~strcmp(phase,'ASCENT')
                landed = true; tTD = t + dt; rTD = r; vTD = v; bTD = b; mpTD = mp;
                r(3) = zg; v = [0; 0; 0];
                phase = 'TOUCHDOWN / SAFED';
                evT(end+1) = tTD; evName{end+1} = 'TOUCHDOWN'; %#ok<AGROW>
                evT(end+1) = tTD + 0.5; evName{end+1} = 'ENGINE SAFED'; %#ok<AGROW>
                tStop = min(tStop, tTD + cfg.tSafe);
            elseif r(3) < zg
                r(3) = zg; v(3) = max(v(3), 0);           % still on the pad at lift-off
            end
        end
        t = t + dt;
    end

    F.t = T_(1:n); F.r = R_(:,1:n); F.v = V_(:,1:n); F.b = B_(:,1:n);
    F.thr = TH_(1:n); F.mp = MP_(1:n); F.w = W_(:,1:n); F.phase = PH_(1:n);
    F.landed = landed; F.tTD = tTD; F.rTD = rTD; F.vTD = vTD; F.bTD = bTD; F.mpTD = mpTD;
    [F.evT, o] = sort(evT); F.evName = evName(o);
end

function [xi, apex] = impactPoint(r0, v0, w, m, cfg, env)
% Instantaneous impact point: ballistic propagation with drag, engine off.
    zg = cfg.L/2; G = [0; 0; -env.g]; hS = 0.05;
    r = r0; v = v0; apex = r(3) - zg;
    for k = 1:4000
        rel = v - w;
        a = -0.5*env.rho*cfg.CdA.*rel.*abs(rel)/m + G;
        v = v + a*hS; r = r + v*hS;
        apex = max(apex, r(3) - zg);
        if r(3) <= zg && v(3) < 0, break; end
    end
    xi = r(1:2);
end

function b = limitTilt(b, tiltMax)
% Keep a unit vector within tiltMax of vertical.
    if b(3) < cos(tiltMax)
        bxy = b(1:2)/(norm(b(1:2)) + 1e-9);
        b = [bxy*sin(tiltMax); cos(tiltMax)];
    end
end

function [outcome, rep] = classifyLanding(F, cfg, crit)
    rep = struct('miss',NaN,'vz',NaN,'vh',NaN,'tilt',NaN);
    if ~F.landed
        outcome = 'MISHAP - NO TOUCHDOWN'; return;
    end
    rep.miss = hypot(F.rTD(1)-cfg.target(1), F.rTD(2)-cfg.target(2));
    rep.vz   = abs(F.vTD(3));
    rep.vh   = hypot(F.vTD(1), F.vTD(2));
    rep.tilt = acosd(max(-1,min(1,F.bTD(3))));
    if rep.vz > crit.maxVz || rep.vh > crit.maxVh
        outcome = 'MISHAP - HARD LANDING';
    elseif rep.tilt > crit.maxTilt
        outcome = 'MISHAP - TIP-OVER RISK';
    elseif rep.miss > crit.padRadius
        outcome = 'OFF-NOMINAL - LANDED OUTSIDE LZ';
    else
        outcome = 'NOMINAL - THE VEHICLE HAS LANDED';
    end
end

function s = fmtT(t)
    if t < 0, sg = '-'; else, sg = '+'; end
    a = abs(t);
    s = sprintf('T%s%02d:%05.2f', sg, floor(a/60), mod(a,60));
end

function p = mkPart(V, F, col, lightMode)
    p.V = V; p.F = F; p.col = col; p.light = lightMode;
end

function R = axisToR(b)
% Rotation that maps the local +z axis onto the unit vector b (Rodrigues).
    z = [0; 0; 1]; b = b/norm(b);
    v = cross(z, b); s = norm(v); c = dot(z, b);
    if s < 1e-9
        if c > 0, R = eye(3); else, R = diag([1 -1 -1]); end
        return;
    end
    K = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
    R = eye(3) + K + K*K*((1 - c)/s^2);
end

function Vw = xform(V0, R, c)
    Vw = (R*V0')' + c;
end

function [V,F] = revolveMesh(zs, rs, n)
    zs = zs(:); rs = rs(:); K = numel(zs);
    ang = linspace(0,2*pi,n+1); ang(end) = [];
    V = zeros(K*n,3);
    for k = 1:K
        V((k-1)*n+(1:n),:) = [rs(k)*cos(ang)' rs(k)*sin(ang)' zs(k)*ones(n,1)];
    end
    F = zeros((K-1)*n,4); r = 0;
    for k = 1:K-1
        for j = 1:n
            j2 = mod(j,n)+1; r = r+1;
            F(r,:) = [(k-1)*n+j (k-1)*n+j2 k*n+j2 k*n+j];
        end
    end
end

function [V,F] = diskMesh(R, n, z, cx, cy)
    ang = linspace(0,2*pi,n+1); ang(end) = [];
    V = [cx cy z; cx+R*cos(ang)' cy+R*sin(ang)' z*ones(n,1)];
    F = nan(n,4);
    for j = 1:n
        F(j,1:3) = [1 1+j 1+mod(j,n)+1];
    end
end

function [V,F] = coneMesh(R, Lc, n)
    ang = linspace(0,2*pi,n+1); ang(end) = [];
    V = [R*cos(ang)' R*sin(ang)' zeros(n,1); 0 0 -Lc];
    F = nan(n,4);
    for j = 1:n
        F(j,1:3) = [j mod(j,n)+1 n+1];
    end
end

function [V,F] = boxMesh(x0,x1,y0,y1,z0,z1)
    V = [x0 y0 z0; x1 y0 z0; x1 y1 z0; x0 y1 z0; x0 y0 z1; x1 y0 z1; x1 y1 z1; x0 y1 z1];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end
