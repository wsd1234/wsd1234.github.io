% MAKE_SHIP_VIDEO  Render the ship-autopilot demo animation to MP4.
%   Loads ship_results.mat from run_ship_sim. 100 s @ 10 fps + cards.
%   Run:  matlab -sd <this folder> -batch "make_ship_video"
root = fileparts(mfilename('fullpath'));
if isempty(root), root = pwd; end
S = load(fullfile(root,'ship_results.mat'));
t = S.t; fps = 10; tv = (0:1/fps:100)';
ip = @(v) interp1(t,v,tv,'linear');
ref = ip(S.ref); psi = ip(S.psi); dact = ip(S.dact); dcmd = ip(S.dcmd);
x = ip(S.x); y = ip(S.y);
xr = cumtrapz(tv,6*sind(ref)); yr = cumtrapz(tv,6*cosd(ref));

Cb = [0 0.447 0.741]; Ck = [0.2 0.2 0.2]; Cr = [0.85 0.325 0.098];
vw = VideoWriter(fullfile(root,'demo_ship_autopilot.mp4'),'MPEG-4');
vw.FrameRate = fps; vw.Quality = 90; open(vw);
fig = figure('Visible','off','Position',[100 100 1280 720],'Color','w');

% ---------- title card ----------
for k = 1:3*fps
    clf;
    annotation('textbox',[0.08 0.55 0.84 0.2],'String','Fuzzy Logic Ship Autopilot', ...
        'FontSize',34,'FontWeight','bold','EdgeColor','none','HorizontalAlignment','center','Color',Cb);
    annotation('textbox',[0.08 0.40 0.84 0.12],'String', ...
        'Mamdani FIS  |  Nomoto Model + Wave Disturbance  |  MATLAB / Simulink', ...
        'FontSize',19,'EdgeColor','none','HorizontalAlignment','center');
    annotation('textbox',[0.08 0.25 0.84 0.12],'String', ...
        'MAEG 5735 Course Project  -  Shaodong Wang', ...
        'FontSize',16,'EdgeColor','none','HorizontalAlignment','center','Color',[0.4 0.4 0.4]);
    writeVideo(vw,print(fig,'-RGBImage','-r0'));
end

% ---------- animation ----------
P = [-22 -7; 10 -7; 22 0; 10 7; -22 7];      % hull outline (m)
for k = 1:numel(tv)
    clf; T = tv(k);
    ax1 = axes('Position',[0.05 0.50 0.90 0.42]); hold on; axis off;
    cx = x(k); cy = y(k)+0;
    xs = 260; ys = xs*302.4/1152;      % equal-scale spans for 1152x302.4 px axes
    xlim([cx-xs/2 cx+xs/2]); ylim([cy-ys/2 cy+ys/2]);
    fill([cx-xs/2 cx+xs/2 cx+xs/2 cx-xs/2],[cy-ys/2 cy-ys/2 cy+ys/2 cy+ys/2], ...
        [0.88 0.94 0.98],'EdgeColor','none');
    plot(xr,yr,'--','Color',[0.55 0.55 0.55],'LineWidth',1.4);      % planned course
    plot(x(1:k),y(1:k),'-','Color',Cb,'LineWidth',1.6);             % wake
    th = 90 - psi(k);
    R = [cosd(th) -sind(th); sind(th) cosd(th)];
    pts = P*R' + [x(k) y(k)];
    fill(pts(:,1),pts(:,2),[0.35 0.45 0.6],'EdgeColor','k','LineWidth',1);
    % rudder indicator at stern
    sr = [x(k) y(k)] + [-22 0]*R';
    rd = th - dact(k);
    re = sr + 10*[cosd(rd) sind(rd)];
    plot([sr(1) re(1)],[sr(2) re(2)],'Color',Cr,'LineWidth',2.5);
    if T < 30, phase = 'Phase 1: course keeping in waves (ref 0\circ)';
    else, phase = 'Phase 2: +20\circ course change'; end
    text(cx-125,cy+29,sprintf('t = %5.1f s   |   %s',T,phase),'FontSize',14,'FontWeight','bold');
    text(cx-125,cy+23,sprintf('heading = %5.2f\\circ   rudder = %5.2f\\circ',psi(k),dact(k)),'FontSize',12,'Color',Cb);
    text(cx+55,cy-30,'dashed = planned course','FontSize',10,'Color',[0.45 0.45 0.45]);

    ax2 = axes('Position',[0.07 0.09 0.40 0.30]); hold on; grid on;
    plot(t,S.ref,'--','Color',Ck,'LineWidth',1.2); plot(t,S.psi,'Color',Cb,'LineWidth',1.4);
    plot(T,psi(k),'o','Color',Cb,'MarkerFaceColor',Cb,'MarkerSize',7);
    xline(T,'k:'); xlim([0 100]); ylim([-6 26]);
    xlabel('Time (s)'); ylabel('Heading (deg)'); title('Heading tracking','FontSize',12);
    legend({'Reference','Fuzzy'},'Location','northwest','FontSize',9);

    ax3 = axes('Position',[0.57 0.09 0.40 0.30]); hold on; grid on;
    plot(t,S.dcmd,'Color',[0.55 0.75 0.9],'LineWidth',1.0);
    plot(t,S.dact,'Color',Cb,'LineWidth',1.4);
    plot(T,dact(k),'o','Color',Cb,'MarkerFaceColor',Cb,'MarkerSize',7);
    xline(T,'k:'); xlim([0 100]); ylim([-35 35]);
    xlabel('Time (s)'); ylabel('Rudder (deg)'); title('Rudder command / actual','FontSize',12);

    writeVideo(vw,print(fig,'-RGBImage','-r0'));
    if abs(T-45) < 1/(2*fps)
        imwrite(print(fig,'-RGBImage','-r0'),fullfile(root,'figures','demo_poster.png'));
    end
    if mod(k,100)==0, fprintf('rendered %d/%d frames\n',k,numel(tv)); end
end

% ---------- end card ----------
for k = 1:5*fps
    clf; m = S.M;
    annotation('textbox',[0.08 0.62 0.84 0.15],'String','Results: Fuzzy Ship Autopilot', ...
        'FontSize',28,'FontWeight','bold','EdgeColor','none','HorizontalAlignment','center','Color',Cb);
    str = { ...
        sprintf('Course-keeping RMSE in waves:  %.2f deg',m.keep_rmse), ...
        sprintf('Course-change overshoot:       %.2f deg',m.change_overshoot), ...
        sprintf('Settling to +/-0.5 deg:         %.1f s',m.settle_s), ...
        sprintf('Rudder RMS / total travel:     %.2f deg / %.0f deg',m.rudder_rms,m.rudder_tv), ...
        'Smooth counter-rudder, no overshoot, helmsman-like rules.'};
    annotation('textbox',[0.12 0.20 0.76 0.40],'String',str,'FontSize',17, ...
        'EdgeColor','none','HorizontalAlignment','left');
    writeVideo(vw,print(fig,'-RGBImage','-r0'));
end
close(vw); close(fig);
fprintf('VIDEO DONE: %s\n',fullfile(root,'demo_ship_autopilot.mp4'));
