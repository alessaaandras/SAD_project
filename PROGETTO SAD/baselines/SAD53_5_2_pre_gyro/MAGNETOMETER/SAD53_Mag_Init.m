function Sensors = SAD53_Mag_Init(Sensors, options)
% PEGASUS-30K bench parameters. All random streams are local.
arguments
    Sensors (1,1) struct = struct()
    options.FixedSeeds (1,4) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 211:214
    options.NoiseSeeds (1,3) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 201:203
end
seeds = [options.FixedSeeds options.NoiseSeeds];
assert(numel(unique(seeds)) == numel(seeds) && all(seeds <= 2^31-1), ...
    'SAD53:Mag:Seeds','Magnetometer seeds must be distinct and within 0..2^31-1.');

m.model = 'NSS PEGASUS-30K';
m.fs_Hz = 10;
m.Ts = 1/m.fs_Hz;
m.range_nT = 60000;                        % Selected range option
m.resolution_nT = 8;                      % Bench value for datasheet <8 nT
m.noise_density_nT_rHz = 16;              % Bench value for datasheet <16 nT/sqrt(Hz)
m.noise_gain = m.noise_density_nT_rHz/sqrt(2);
m.noise_sigma_nT = m.noise_gain/sqrt(m.Ts);
m.noise_var_nT2 = m.noise_sigma_nT^2;
m.seed_n = options.NoiseSeeds;
m.seed_fixed = options.FixedSeeds;
m.quantize = true;

m.A_MB = eye(3);
m.mis_angles_rad = deg2rad(0.2/3)*draw(m.seed_fixed(1));
x = m.mis_angles_rad(1); y = m.mis_angles_rad(2); z = m.mis_angles_rad(3);
Rx = [1 0 0; 0 cos(x) sin(x); 0 -sin(x) cos(x)];
Ry = [cos(y) 0 -sin(y); 0 1 0; sin(y) 0 cos(y)];
Rz = [cos(z) sin(z) 0; -sin(z) cos(z) 0; 0 0 1];
m.A_mis = Rx*Ry*Rz;
assert(norm(m.A_mis*m.A_mis'-eye(3),'fro') < 1e-12 && ...
    abs(det(m.A_mis)-1) < 1e-12,'Invalid misalignment DCM.');

% Order xy, xz, yz. A positive angle increases separation beyond pi/2.
% Interpreting the datasheet limit as 3 sigma is a project assumption.
m.nonorth_angles_rad = deg2rad(1/3)*draw(m.seed_fixed(2));
g = -sin(m.nonorth_angles_rad);
gram = [1 g(1) g(2); g(1) 1 g(3); g(2) g(3) 1];
[~,notPositiveDefinite] = chol(gram);
assert(notPositiveDefinite == 0,'Incompatible sensitive-axis angles.');
% Symmetric positive root: unit rows with the prescribed Gram matrix and
% identity rotation in the polar decomposition.
m.O_nonorth = sqrtm(gram);

m.scale = (0.001/3)*draw(m.seed_fixed(3));
m.M_scale = diag(1 + m.scale);
m.b0 = (150/3)*draw(m.seed_fixed(4));      % Residual after calibration [nT]
Sensors.Mag = m;
end

function sample = draw(seed)
stream = RandStream('mt19937ar','Seed',seed);
sample = randn(stream,3,1);
end
