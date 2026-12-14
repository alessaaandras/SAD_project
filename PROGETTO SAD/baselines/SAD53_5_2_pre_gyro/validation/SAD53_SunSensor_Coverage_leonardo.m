%% SAD-53 - Leonardo S3 Coverage Test

validationFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(validationFolder);

addpath(fullfile(projectFolder,'SUN_SENSORS'));

SAD53_Sensors_Init;

Ntest = 50000;

%% Generate directions uniformly on a sphere

k = (0:Ntest-1)';
z = 1 - 2*(k + 0.5)/Ntest;
phi = pi*(3-sqrt(5))*k;

sunDirs_B = [sqrt(1-z.^2).*cos(phi), ...
    sqrt(1-z.^2).*sin(phi), ...
    z]';

%% Sensor geometry from initialization script

n5 = Sensors.Sun.axes_B;
rSensor = Sensors.Sun.pos_B;

%% Rectangular field of view

visibleFOV = false(Sensors.Sun.N,Ntest);

for i = 1:Sensors.Sun.N

    % Sun directions in the local sensor frame
    s_S = Sensors.Sun.A_SB(:,:,i)*sunDirs_B;

    % Local incidence angles [deg]
    alpha_x = atan2d(s_S(1,:),s_S(3,:));
    alpha_y = atan2d(s_S(2,:),s_S(3,:));

    % Rectangular FOV and front hemisphere
    visibleFOV(i,:) = ...
        (abs(alpha_x) <= Sensors.Sun.FOV_half_x_deg) & ...
        (abs(alpha_y) <= Sensors.Sun.FOV_half_y_deg) & ...
        (s_S(3,:) > 0);

end

%% Initial geometric coverage

visible = visibleFOV;

coverageGeom = 100*mean(any(visibleFOV,1));
uncoveredGeom = sum(~any(visibleFOV,1));

fprintf('\nLEONARDO S3 - GEOMETRIC COVERAGE\n');
fprintf('Coverage: %.5f %%\n',coverageGeom);
fprintf('Uncovered directions: %d / %d\n', ...
    uncoveredGeom,Ntest);

%% Solar panel geometry

L_panel = 1.35;
W_panel = 1.00;
z_panel = -0.20;



%% Check intersections with the three solar panels

for i = 1:5

    for j = 1:3

        phi = (j-1)*2*pi/3;

        er = [cos(phi);sin(phi);0];
        et = [-sin(phi);cos(phi);0];

        % Ray: r = rSensor + t * sunDirection
        dz = sunDirs_B(3,:);

        t = nan(1,Ntest);
        valid = abs(dz) > 1e-12;

        t(valid) = (z_panel-rSensor(3,i))./dz(valid);
        t(t <= 0) = NaN;

        % Intersection with panel plane
        x = rSensor(1,i) + t.*sunDirs_B(1,:);
        y = rSensor(2,i) + t.*sunDirs_B(2,:);

        radial = er(1)*x + er(2)*y;
        lateral = et(1)*x + et(2)*y;

        % Check whether intersection lies inside panel
        blocked = radial >= apothem & ...
            radial <= apothem+L_panel & ...
            abs(lateral) <= W_panel/2;

        visible(i,blocked) = false;

    end
end

%% Results

coverageBefore = 100*mean(any(visibleFOV,1));
coverageAfter  = 100*mean(any(visible,1));

lostDirections = sum(any(visibleFOV,1) & ...
    ~any(visible,1));

fprintf('\nPANEL OBSTRUCTION TEST\n');
fprintf('Coverage before: %.5f %%\n',coverageBefore);
fprintf('Coverage after:  %.5f %%\n',coverageAfter);
fprintf('Directions lost: %d / %d\n', ...
    lostDirections,Ntest);

for i = 1:5
    blockedCount = sum(visibleFOV(i,:) & ~visible(i,:));
    fprintf('Sensor %d: %d rays obstructed\n', ...
        i,blockedCount);
end
