% MAKE_SHIP_VIDEO  Render the ship autopilot demo animation to MP4.
%   Top-down view: ship hull + rudder, planned vs actual track, live heading/rudder plots.
%   100 s scenario at 10 fps + 3 s title + 5 s results card = 108 s.

here = fileparts(mfilename('fullpath')); cd(here);
S = load('ship_results.mat');
tt=S.tt; psi=S.psi; dact=S.dact; rf=S.rf; x=S.x; y=S.y; M=S.M;

fps = 10; dt = 1/fps;
tv = (0:dt:100)';
psiv = interp1(tt,psi,tv); dav = interp1(tt,dact,tv);
xv = interp1(tt,x,tv); yv = interp1(tt,y,tv); rfv = interp1(tt,rf,tv);
xr = cumsum([0; 6*sin(rfv(1:end-1)*pi/180).*diff(tv)]);
yr = cumsum([0; 6*cos(rfv(1:end-1)*pi/180).*diff(tv)]);

vw = 1280; vh = 720;
f = figure('Position',[60 60 vw vh],'Color','w','Renderer','painters');
vid = VideoWriter('demo_ship_autopilot.mp4','MPEG-4'); vid.FrameRate = fps; vid.Quality = 90;
open(vid);

blue=[0 0.447 0.741]; orange=[0.85 0.325 0.098]; grey=[0.45 0.45 0.45];
hull = [-22 -7; 10 -7; 22 0; 10 7; -22 7];   % ship outline, bow at +x (m)

writeFrame = @() writeVideo(vid, getframe(f, [0 0 vw vh]));

% ---- title card 3 s ----
for k = 1:3*fps
    clf(f);
    annotation('textbox',[0 0 1 1],'String',{'Fuzzy Logic Ship Autopilot', ...
        'MAEG 5735 Course Project - Shaodong Wang (CUHK)', ...
        '25-rule Mamdani controller | Nomoto ship model | wave disturbance'}, ...
        'FontSize',22,'FontWeight','bold','EdgeColor','none','HorizontalAlignment','center', ...
        'VerticalAlignment','middle','Color',[0.12 0.22 0.4]);
    writeFrame();
end

% ---- animation ----
for k = 1:numel(tv)
    clf(f);
    % left: top-down sea view
    ax1 = axes('Position',[0.03 0.08 0.52 0.84]); hold(ax1,'on');
    cx = x(k); cy = y(k)+0;
    xs = 260; ys = xs*302.4/1152;      % equal-scale window (1152x320 axes)
    xlim(ax1, [cx-xs/2 cx+xs/2]); ylim(ax1, [cy-ys/2 cy+ys/2]);
    fill(ax1,[-260 260 260 -260],[-260 -260 260 260],[0.93 0.96 0.99],'EdgeColor','none');
    fill(ax1,[-xs xs xs -xs],[-ys -ys ys ys],[0.93 0.96 0.99],'EdgeColor','none');
    plot(ax1,xr,yr,'--','Color',grey,'LineWidth',1.2);
    plot(ax1,xv(1:k),yv(1:k),'Color',blue,'LineWidth',1.5);
    th = (90-psiv(k))*pi/180;             % heading: 0 deg = north (+y)
    R = [cos(th) -sin(th); sin(th) cos(th)];
    pts = P*R' + [x(k) y(k)];
    fill(ax1,pts(:,1),pts(:,2),[0.35 0.45 0.6],'EdgeColor','k','LineWidth',1);
    % rudder line at stern
    st = [-22 0]*R' + [x(k) y(k)];
    rd = th - dav(k)*pi/180;
    plot(ax1,[st(1) st(1)+10*cos(rd)],[st(2) st(2)+10*sin(rd)],'Color',orange,'LineWidth',2.5);
    text(ax1,cx-125,cy+29,sprintf('t = %5.1f s',tv(k)),'FontSize',13,'FontWeight','bold');
    text(ax1,cx-125,cy+23,sprintf('heading = %6.2f deg   rudder = %6.2f deg',psiv(k),dav(k)),'FontSize',11);
    text(ax1,cx+55,cy-30,'dashed = planned course','FontSize',9,'Color',grey);
    xlabel(ax1,'East (m)'); ylabel(ax1,'North (m)');
    title(ax1,'Track over ground (V = 6 m/s)');
    % right top: heading
    ax2 = axes('Position',[0.60 0.55 0.37 0.37]); hold(ax2,'on');
    plot(ax2,tv,rfv,'--','Color',grey,'LineWidth',1.2);
    plot(ax2,tv(1:k),psiv(1:k),'Color',blue,'LineWidth',1.5);
    plot(ax2,tv(k),psiv(k),'o','Color',blue,'MarkerFaceColor',blue,'MarkerSize',4);
    xlim(ax2,[0 100]); ylim(ax2,[-5 25]); grid(ax2,'on');
    xlabel(ax2,'Time (s)'); ylabel(ax2,'Heading (deg)');
    title(ax2,'Heading: keep 0 deg, then change to 20 deg');
    legend(ax2,{'Reference','Fuzzy autopilot'},'Location','southeast','FontSize',8);
    % right bottom: rudder
    ax3 = axes('Position',[0.60 0.10 0.37 0.37]); hold(ax3,'on');
    plot(ax3,tv(1:k),dav(1:k),'Color',blue,'LineWidth',1.3);
    plot(ax3,tv(k),dav(k),'o','Color',blue,'MarkerFaceColor',blue,'MarkerSize',4);
    xlim(ax3,[0 100]); ylim(ax3,[-20 20]); grid(ax3,'on');
    xlabel(ax3,'Time (s)'); ylabel(ax3,'Rudder (deg)');
    title(ax3,'Rudder activity (servo rate 5 deg/s, limit 35 deg)');
    writeFrame();
end

% ---- results card 5 s ----
for k = 1:5*fps
    clf(f);
    annotation('textbox',[0 0 1 1],'String',{ ...
        'Results (MATLAB / Simulink, 100 s scenario)', ...
        sprintf('Course-keeping RMSE in waves: %.3f deg (max dev %.3f deg)',M.keep_rmse,M.keep_maxdev), ...
        sprintf('20 deg course change: overshoot %.2f deg, settling to +/-0.5 deg in %.1f s',M.change_overshoot,M.settle_s), ...
        sprintf('Rudder: RMS %.2f deg, peak %.1f deg, total travel %.1f deg',M.rudder_rms,M.rudder_max,M.rudder_tv), ...
        'Fuzzy controller = 25 helmsman rules, min-max inference, centroid defuzzification'}, ...
        'FontSize',18,'EdgeColor','none','HorizontalAlignment','center','VerticalAlignment','middle', ...
        'Color',[0.12 0.22 0.4]);
    writeFrame();
end
close(vid); close(f);
fprintf('Video written: demo_ship_autopilot.mp4\n');
