% Simulation parameters
simTime = 500; % Total simulation time
dt = 0.1; % Time step
% Start simulation
out = sim('Multimedium_Vehicle_final_position.slx', simTime);
tt    = out.simout.Time;
z     = -out.simout.Data(:, 3);
y     = out.simout.Data(:, 2);
x     = out.simout.Data(:, 1);
yaw   = out.simout1.Data(:, 3);
roll  = out.simout1.Data(:, 1);
pitch = out.simout1.Data(:, 2);
psi1 = yaw;
phi = roll;
theta = pitch;
%% Define design parameters for the drone 
D2R = pi/180;
R2D = 180/pi;
b   = 4.6;   % the length of total square cover by whole body of quadcopter in meter
a   = b/3;   % the legth of small square base of quadcopter(b/4)
H   = 0.66;  % hight of drone in Z direction (4cm)
H_m = H+H/2; % hight of motor in z direction (5 cm)
r_p = b/3;   % radius of propeller
%% Conversions for transformations of the drone 
ro = 45*D2R;                   % angle by which rotate the base of quadcopter
Ri = [cos(ro) -sin(ro) 0;
      sin(ro) cos(ro)  0;
       0       0       1];     % rotation matrix to rotate the coordinates of base 
base_co = [-a/2  a/2 a/2 -a/2; % Coordinates of Base 
           -a/2 -a/2 a/2 a/2;
             0    0   0   0];
base = Ri*base_co;             % rotate base Coordinates by 45 degree 
to = linspace(0, 2*pi);
xp = r_p*cos(to);
yp = r_p*sin(to);
zp = zeros(1,length(to));
%% Define Figure plot 
fig1 = figure('pos', [0 45 1280 720], 'Resize', 'off', ...
              'MenuBar', 'none', 'ToolBar', 'none');
hg   = gca;
view(-35, 22);  % angled 3D view -- keeps the water/land split, air square, and full trajectory clearly visible
grid on;
axis equal;
%% Draw cube here 
% Water box and an adjacent terrestrial (land) patch, both spanning the
% same depth (z = -30 to 0), split along x -- matching the reference
% plot_custom_cube design (blue water block + adjacent brown land block),
% just rescaled to this script's -30..30 bounds instead of -40..40.
a = -pi : pi/2 : pi;                                % Define Corners
ph = pi/4;                                          % Define Angular Orientation ('Phase')

xWaterMin = -30; xSplit = 15; xMax = 30;
yMin = -30; yMax = 30;
zBottom = -30; zTop = 0;

cubeFaces = [1 2 3 4;   % Bottom face
             5 6 7 8;   % Top face
             1 2 6 5;   % Side face
             2 3 7 6;   % Side face
             3 4 8 7;   % Side face
             4 1 5 8];  % Side face

water_vertices = [
    xWaterMin yMin zBottom;
    xSplit    yMin zBottom;
    xSplit    yMax zBottom;
    xWaterMin yMax zBottom;
    xWaterMin yMin zTop;
    xSplit    yMin zTop;
    xSplit    yMax zTop;
    xWaterMin yMax zTop];

land_vertices = [
    xSplit yMin zBottom;
    xMax   yMin zBottom;
    xMax   yMax zBottom;
    xSplit yMax zBottom;
    xSplit yMin zTop;
    xMax   yMin zTop;
    xMax   yMax zTop;
    xSplit yMax zTop];

hold on
patch('Vertices', water_vertices, 'Faces', cubeFaces, ...
      'FaceColor', [0.5843 0.8157 0.9882], 'FaceAlpha', 0.45, ...
      'EdgeColor', 'b', 'LineWidth', 2, 'Parent', hg);        % Water block
patch('Vertices', land_vertices, 'Faces', cubeFaces, ...
      'FaceColor', [0.8 0.52 0.25], 'FaceAlpha', 0.7, ...
      'EdgeColor', 'k', 'LineWidth', 2, 'Parent', hg);        % Terrestrial (land) block
hold off
axis([ -30  30    -30  30    -30  30]);
% grid on
%% Remaining plot axis information 
 title('Trajectory tracking of hybrid multimedium vehicle','FontName', 'Times New Roman','FontSize',28,'FontWeight', 'bold')
xlabel('X[m]','FontName', 'Times New Roman','FontSize',20);
ylabel('Y[m]','FontName', 'Times New Roman','FontSize',20);
zlabel('Z[m]','FontName', 'Times New Roman','FontSize',20);
 hold(gca, 'on');
 
%% Design Different parts
% design the base square
 drone(1) = patch([base(1,:)],[base(2,:)],[base(3,:)],'r');
 drone(2) = patch([base(1,:)],[base(2,:)],[base(3,:)+H],'r');
 alpha(drone(1:2),0.9);
% design 2 parpendiculer legs of quadcopter 
 [xcylinder, ycylinder, zcylinder] = cylinder([H/2 H/2]);
 drone(3) =  surface(b*zcylinder-b/2,ycylinder,xcylinder+H/2,'facecolor','b');
 drone(4) =  surface(ycylinder,b*zcylinder-b/2,xcylinder+H/2,'facecolor','b') ; 
 alpha(drone(3:4),0.7);
% design 4 cylindrical motors 
 drone(5) = surface(xcylinder+b/2,ycylinder,H_m*zcylinder+H/2,'facecolor','r');
 drone(6) = surface(xcylinder-b/2,ycylinder,H_m*zcylinder+H/2,'facecolor','r');
 drone(7) = surface(xcylinder,ycylinder+b/2,H_m*zcylinder+H/2,'facecolor','r');
 drone(8) = surface(xcylinder,ycylinder-b/2,H_m*zcylinder+H/2,'facecolor','r');
 alpha(drone(5:8),0.9);
% design 4 propellers
 drone(9)  = patch(xp+b/2,yp,zp+(H_m+H/2),'c','LineWidth',0.8);
 drone(10) = patch(xp-b/2,yp,zp+(H_m+H/2),'c','LineWidth',0.8);
 drone(11) = patch(xp,yp+b/2,zp+(H_m+H/2),'p','LineWidth',0.8);
 drone(12) = patch(xp,yp-b/2,zp+(H_m+H/2),'p','LineWidth',0.8);
 alpha(drone(9:12),0.3);
%% create a group object and parent surface
  combinedobject = hgtransform('Parent',hg);
  set(drone,'Parent',combinedobject)
    x_ref = [0,  0, 10, 10,  0,  0, 0];
    y_ref = [0,  0,  0, 10, 10,  0, 0];
    z_ref = [0, -10, -10, -10, -10, -10, 0];
    % Mirrored reference trajectory in air (same square, mirrored about z=0)
    x_ref_air = [0,  0, 10, 10,  0,  0, 0];
    y_ref_air = [0,  0,  0, 10, 10,  0, 0];
    z_ref_air = -z_ref;

%% Draw the static reference squares ONCE (outside the loop)
% These never change frame to frame, so they no longer get re-created
% (and left behind, uncleared) on every iteration.
 scatter3(0,0,-10,'r','LineWidth',4)
 scatter3(10,0,-10,'r','LineWidth',4)
 scatter3(10,10,-10,'r','LineWidth',4)
 scatter3(0,10,-10,'r','LineWidth',4)
 scatter3(0,0,0,'r','LineWidth',4)

 for j = 1:6
    plot3(x_ref(j:j+1), y_ref(j:j+1), z_ref(j:j+1), 'b', 'LineWidth', 2);
 end

 % Mirrored square in air, connected to the water square through the origin
 scatter3(0,0,10,'r','LineWidth',4)
 scatter3(10,0,10,'r','LineWidth',4)
 scatter3(10,10,10,'r','LineWidth',4)
 scatter3(0,10,10,'r','LineWidth',4)

 for j = 1:6
    plot3(x_ref_air(j:j+1), y_ref_air(j:j+1), z_ref_air(j:j+1), 'b', 'LineWidth', 2);
 end

%% Growing trajectory path via animatedline (O(1) append per frame,
%% instead of re-copying the whole growing x(1:i)/y(1:i)/z(1:i) array
%% every frame, which was the remaining source of the slowdown)
 path = animatedline('Color','k','LineWidth',1);
 prevIdx = 0;

%% Pick frames by SIMULATED TIME, not by sample count, and use two
% different time steps for two different phases:
%  - Phase 1 (t = 0 to 50s): the drone actually descends from z=0 down
%    to z=-10 here, so we use a small time step to render that motion
%    visibly instead of jumping straight to z=-10.
%  - Phase 2 (t > 50s): everything after that.
% Both are now smaller than before (denser frames per simulated second)
% to slow down the recorded video's playback pace WITHOUT lowering
% FrameRate -- more frames covering the same simulated time means each
% simulated second takes longer to play back, at the same smooth fps.
% As before, stepping by simulated time (not sample count) keeps pacing
% uniform even where the solver packs in extra samples near switch points.
 phase1EndTime = 50;
 phase1Dt = 0.25; % seconds of simulated time per frame during the descent
 phase2Dt = 0.5;  % seconds of simulated time per frame after that

 frameTimes = [0:phase1Dt:phase1EndTime, (phase1EndTime+phase2Dt):phase2Dt:tt(end)];
 frameIdx = zeros(1, numel(frameTimes));
 for k = 1:numel(frameTimes)
     frameIdx(k) = find(tt >= frameTimes(k), 1, 'first');
 end
 frameIdx = unique(frameIdx, 'stable');

%% Set up video recording -- saves as .mp4 once the animation finishes.
% MPEG-4 isn't supported by VideoWriter on Linux (e.g. MATLAB Online), so
% this falls back to Motion JPEG AVI there and lets you know it did.
videoBaseName = 'trajectory_recording';
try
    vidObj = VideoWriter(videoBaseName, 'MPEG-4');
    usingMp4 = true;
catch
    vidObj = VideoWriter(videoBaseName, 'Motion JPEG AVI');
    usingMp4 = false;
    warning('MPEG-4 is not supported on this platform, saving as %s.avi instead of .mp4.', videoBaseName);
end
vidObj.FrameRate = 20;
open(vidObj);

% Fixed 16:9 output size for every frame written to the video. The figure
% itself is locked to this exact pixel size ('Resize','off'), but as a
% safety net against renderer quirks, any captured frame that doesn't
% come back at exactly this size gets letterbox-padded (never
% stretched/distorted) to fit -- this is what was causing the aspect
% ratio to look "squished" around t=50 before.
 targetW = 1280;
 targetH = 720;

 for i = frameIdx
     addpoints(path, x(prevIdx+1:i), y(prevIdx+1:i), z(prevIdx+1:i));
     prevIdx = i;

     translation = makehgtform('translate',...
                               [x(i) y(i) z(i)]);
     rotation1 = makehgtform('xrotate',(pi/180)*(roll(i)));
     rotation2 = makehgtform('yrotate',(pi/180)*(pitch(i)));
     rotation3 = makehgtform('zrotate',yaw(i));
     set(combinedobject,'matrix',...
          translation*rotation3*rotation2*rotation1);
      dispstr1 = string( num2str( x(i),'%.1f' ) );
      dispstr2 = string( num2str( y(i),'%.1f' ) );
      dispstr3 = string( num2str( z(i),'%.1f' ) );
      dispstr4 = string( num2str( tt(i),'%.1f' ) );
      subtitle('Inertial Position ['+dispstr1+' , '+dispstr2+' , '+dispstr3+'] , Time [' + dispstr4...
                + ']','FontName', 'Times New Roman','FontSize',22,'Color',[0.5 0.5 0.5]); 
      drawnow limitrate

      frame = getframe(fig1);
      frame.cdata = fitFrameToSize(frame.cdata, targetH, targetW);
      writeVideo(vidObj, frame);

    pause(0.1);
end

close(vidObj);
if usingMp4
    fprintf('Recording saved to %s.mp4\n', videoBaseName);
else
    fprintf('Recording saved to %s.avi\n', videoBaseName);
end

function outImg = fitFrameToSize(img, targetH, targetW)
% Fit img into a targetH x targetW canvas WITHOUT distorting its aspect
% ratio. Scales img down/up to fit within the target box, then pads the
% leftover space (letterbox/pillarbox) with black so every frame written
% to the video is exactly targetH x targetW, regardless of small
% variations in what getframe() returns between calls.
    [h, w, c] = size(img);
    if h == targetH && w == targetW
        outImg = img;
        return;
    end
    scale = min(targetW / w, targetH / h);
    newW = max(1, round(w * scale));
    newH = max(1, round(h * scale));
    resized = imresize(img, [newH newW]);

    outImg = uint8(0) * ones(targetH, targetW, c, 'uint8');
    rowOffset = floor((targetH - newH) / 2);
    colOffset = floor((targetW - newW) / 2);
    outImg(rowOffset+1:rowOffset+newH, colOffset+1:colOffset+newW, :) = resized;
end