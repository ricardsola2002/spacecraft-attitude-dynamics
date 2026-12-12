
function attitudePlayer(t, A_BL, Ad)

%% Playback settings

N = length(t);

playing = true;
loopPlayback = true;
speed = 5;
currentTime = t(1);

R_des = Ad';

colors = [0.85 0.15 0.15;
          0.15 0.70 0.20;
          0.15 0.35 0.90];

labels = {'X_B','Y_B','Z_B'};

%% Create interface

fig = uifigure( ...
    'Name','Spacecraft Attitude Player', ...
    'Position',[100 100 900 700]);

layout = uigridlayout(fig,[5 4]);

layout.RowHeight = {'1x',30,40,40,25};
layout.ColumnWidth = {'1x','1x','1x','1x'};

%% 3D axes

ax = uiaxes(layout);

ax.Layout.Row = 1;
ax.Layout.Column = [1 4];

hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');
axis(ax,'vis3d');

view(ax,35,25);

xlim(ax,[-1.3 1.3]);
ylim(ax,[-1.3 1.3]);
zlim(ax,[-1.3 1.3]);

xlabel(ax,'X LVLH');
ylabel(ax,'Y LVLH');
zlabel(ax,'Z LVLH');

title(ax,'Desired vs Actual Attitude');

%% Desired attitude (dashed)

for j = 1:3

    plot3(ax,[0 R_des(1,j)],[0 R_des(2,j)],[0 R_des(3,j)],...
        'Color',colors(j,:),...
        'LineStyle','--',...
        'LineWidth',1.5);

end

%% Actual attitude (solid)

R = A_BL(:,:,1)';

arrows = gobjects(3,1);
axisLabels = gobjects(3,1);

for j = 1:3

    arrows(j) = plot3(ax,[0 R(1,j)],[0 R(2,j)],[0 R(3,j)],...
        'Color',colors(j,:),...
        'LineWidth',3,...
        'Marker','o',...
        'MarkerIndices',2,...
        'MarkerSize',7,...
        'MarkerFaceColor',colors(j,:),...
        'MarkerEdgeColor',colors(j,:));

    axisLabels(j) = text(ax,...
        1.1*R(1,j),...
        1.1*R(2,j),...
        1.1*R(3,j),...
        labels{j},...
        'Color',colors(j,:),...
        'FontWeight','bold');

end

%% Time and attitude error display

timeLabel = uilabel(layout);
timeLabel.Layout.Row = 2;
timeLabel.Layout.Column = [1 2];

errorLabel = uilabel(layout);
errorLabel.Layout.Row = 2;
errorLabel.Layout.Column = [3 4];
errorLabel.HorizontalAlignment = 'right';

%% Timeline slider

timeline = uislider(layout,...
    'Limits',[t(1),t(end)],...
    'Value',t(1));

timeline.Layout.Row = 3;
timeline.Layout.Column = [1 4];

timeline.ValueChangingFcn = ...
    @(~,event) seek(event.Value);

timeline.ValueChangedFcn = ...
    @(src,~) seek(src.Value);

%% Playback controls

restartButton = uibutton(layout,...
    'Text','Restart',...
    'ButtonPushedFcn',@(~,~) restart());

restartButton.Layout.Row = 4;
restartButton.Layout.Column = 1;

playButton = uibutton(layout,...
    'Text','Pause',...
    'ButtonPushedFcn',@(~,~) togglePlayback());

playButton.Layout.Row = 4;
playButton.Layout.Column = 2;

loopButton = uibutton(layout,'state',...
    'Text','Loop',...
    'Value',true,...
    'ValueChangedFcn',@(src,~) setLoop(src.Value));

loopButton.Layout.Row = 4;
loopButton.Layout.Column = 3;

speedMenu = uidropdown(layout,...
    'Items',{'0.25x','0.5x','1x','2x','5x',...
             '10x','20x','50x','100x'},...
    'ItemsData',[0.25 0.5 1 2 5 10 20 50 100],...
    'Value',speed,...
    'ValueChangedFcn',@(src,~) setSpeed(src.Value));

speedMenu.Layout.Row = 4;
speedMenu.Layout.Column = 4;

%% Description

description = uilabel(layout,...
    'Text','Dashed: desired attitude | Solid: actual attitude',...
    'HorizontalAlignment','center');

description.Layout.Row = 5;
description.Layout.Column = [1 4];

%% Animation timer

fps = 30;

clock = tic;

playerTimer = timer(...
    'ExecutionMode','fixedSpacing',...
    'Period',1/fps,...
    'TimerFcn',@updatePlayback);

fig.CloseRequestFcn = @closePlayer;

drawFrame();
start(playerTimer);

%% Playback functions

    function updatePlayback(~,~)

        if ~isvalid(fig)
            return
        end

        dt = toc(clock);
        clock = tic;

        if ~playing
            return
        end

        currentTime = currentTime + speed*dt;

        if currentTime >= t(end)

            if loopPlayback

                currentTime = t(1) + ...
                    mod(currentTime-t(1),t(end)-t(1));

            else

                currentTime = t(end);
                playing = false;
                playButton.Text = 'Play';

            end

        end

        timeline.Value = currentTime;

        drawFrame();

    end

%% Draw current attitude

    function drawFrame()

        k = interp1(t,1:N,currentTime,'nearest');

        R = A_BL(:,:,k)';

        for jj = 1:3

            arrows(jj).XData = [0 R(1,jj)];
            arrows(jj).YData = [0 R(2,jj)];
            arrows(jj).ZData = [0 R(3,jj)];

            axisLabels(jj).Position = 1.1*R(:,jj)';

        end

        % Relative attitude error

        E = A_BL(:,:,k)*Ad';

        c = (trace(E)-1)/2;
        c = min(1,max(-1,c));

        phi = acosd(c);

        timeLabel.Text = sprintf(...
            'Time: %.2f / %.2f s',currentTime,t(end));

        errorLabel.Text = sprintf(...
            'Attitude error: %.4f deg',phi);

        drawnow limitrate nocallbacks;

    end

%% Play and pause

    function togglePlayback()

        playing = ~playing;

        if playing

            if currentTime >= t(end)
                currentTime = t(1);
            end

            playButton.Text = 'Pause';

        else

            playButton.Text = 'Play';

        end

        clock = tic;

    end

%% Restart

    function restart()

        currentTime = t(1);
        timeline.Value = currentTime;

        clock = tic;

        drawFrame();

    end

%% Seek through simulation

    function seek(value)

        currentTime = value;
        clock = tic;

        drawFrame();

    end

%% Change playback speed

    function setSpeed(value)

        speed = value;
        clock = tic;

    end

%% Enable or disable looping

    function setLoop(value)

        loopPlayback = value;

    end

%% Close player

    function closePlayer(~,~)

        stop(playerTimer);
        delete(playerTimer);
        delete(fig);

    end

end
