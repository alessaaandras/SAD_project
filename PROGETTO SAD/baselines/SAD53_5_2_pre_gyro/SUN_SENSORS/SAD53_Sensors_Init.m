%% SAD-53 - Sensor Parameters


%% Sun Sensor configuration

Sensors.Sun.model = 'Leonardo S3';
Sensors.Sun.N = 5;

% Field of view - rectangular approximation
Sensors.Sun.FOV_half_x_deg = 64;
Sensors.Sun.FOV_half_y_deg = 64;

% Inscribed cone - conservative geometric reference
Sensors.Sun.FOV_half_deg = 64;

% Digital sensor characteristics
Sensors.Sun.fs_Hz = 10;                  % [Hz]
Sensors.Sun.Ts = 1/Sensors.Sun.fs_Hz;    % [s]

% Manufacturer performance specifications
Sensors.Sun.accuracy_2sigma_deg = 0.02;  % Upper reference value
Sensors.Sun.resolution_deg = 0.005;      % Upper reference value



%% Sun Sensor - Measurement noise

% Zero-mean Gaussian measurement noise
Sensors.Sun.noise_mean_deg = 0;

% Standard deviation from the 2-sigma accuracy
Sensors.Sun.noise_sigma_deg = ...
    Sensors.Sun.accuracy_2sigma_deg/2;

% Noise variance [deg^2]
Sensors.Sun.noise_var_deg2 = ...
    Sensors.Sun.noise_sigma_deg^2;

% Different random seeds for X and Y channels
Sensors.Sun.noise_seed = reshape(101:110,2,5);



%% Sensor orientations in Body frame

az = [60 180 300];

n_side = [cosd(az); % direzione verso cui guarda ognuno dei pannelli
    sind(az);
    zeros(1,3)];

Sensors.Sun.axes_B = [n_side, ...  % direzione dei pannelli sopra e sotto
    [0;0;1], ...
    [0;0;-1]];


%% Sensor mounting positions [m]

R_bus = 0.854;
H_bus = 1.85;

apothem = R_bus*cos(pi/6);

Sensors.Sun.pos_B = ...
    [apothem*n_side, ...
    [0;0;H_bus/2], ...
    [0;0;-H_bus/2]];



%% Reference frames of all 5 Sun Sensors

% A 3x3 rotation matrix for each sensor
Sensors.Sun.A_SB = zeros(3,3,Sensors.Sun.N);

for i = 1:Sensors.Sun.N

    % Optical axis of sensor i, expressed in Body frame
    z_i = Sensors.Sun.axes_B(:,i);

    % Auxiliary direction used to construct local axes
    if abs(z_i(3)) < 0.9
        ref = [0;0;1];
    else
        ref = [1;0;0];
    end

    % Local x-axis
    x_i = cross(ref,z_i);
    x_i = x_i/norm(x_i);

    % Local y-axis (right-handed frame)
    y_i = cross(z_i,x_i);

    % DCM from Body frame to Sensor frame
    A_i = [x_i';
        y_i';
        z_i'];

    Sensors.Sun.A_SB(:,:,i) = A_i;

    % Verify the rotation matrix
    assert(norm(A_i*A_i'-eye(3),'fro') < 1e-12);
    assert(abs(det(A_i)-1) < 1e-12);

end

disp('All 5 Sun Sensor reference frames initialized');




%% M11 - Fixed Sun Sensor mounting errors
% Optional caller variable. The shared init defaults to the nominal mounting.
if exist('SAD53_SunMisalignmentOptions','var')
    Sensors.Sun = SAD53_Sun_Misalignment(Sensors.Sun,SAD53_SunMisalignmentOptions);
else
    Sensors.Sun = SAD53_Sun_Misalignment(Sensors.Sun,struct());
end
