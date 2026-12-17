function Sensors = SAD53_Gyro_Init(options)
% Build the isolated ASTRIX NS Standard Performance configuration in SI.
% Empty deterministic overrides select an independent draw at run setup.
arguments
    options.Ts (1,1) double {mustBeFinite,mustBePositive} = 0.1
    options.Delay (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 0
    options.A_SB (3,3) double {mustBeReal,mustBeFinite} = eye(3)
    options.Theta (3,1) double {mustBeReal,mustBeFinite} = zeros(3,1)
    options.Bias0 double = []
    options.Scale double = []
    options.Nonorthogonality double = []
    options.ARW (1,1) logical = true
    options.RRW (1,1) logical = true
    options.EnableBias (1,1) logical = true
    options.EnableScale (1,1) logical = true
    options.EnableNonorthogonality (1,1) logical = true
    options.Quantize (1,1) logical = false
    options.QuantizationStep double = []
    options.Seeds (1,9) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = ...
        [101 102 103 123 124 125 456 457 458]
end
assert(norm(options.A_SB*options.A_SB'-eye(3),'fro') <= 1e-12 && ...
    abs(det(options.A_SB)-1) <= 1e-12, 'SAD53:Gyro:Mounting', ...
    'A_SB must be a proper rotation from B to S.');
assert(numel(unique(options.Seeds))==9 && all(options.Seeds<=2^31-1), ...
    'SAD53:Gyro:Seeds','All nine seeds must be distinct and within 0..2^31-1.');
if options.Quantize
    validateattributes(options.QuantizationStep,{'double'}, ...
        {'scalar','real','finite','positive'},mfilename,'QuantizationStep');
elseif ~isempty(options.QuantizationStep)
    validateattributes(options.QuantizationStep,{'double'}, ...
        {'scalar','real','finite','positive'},mfilename,'QuantizationStep');
end
g.Hardware = 'ASTRIX NS Standard Performance';
g.Ts = options.Ts;
g.Delay = options.Delay;
g.A_SB = options.A_SB;
g.Theta = options.Theta;
x = g.Theta(1); y = g.Theta(2); z = g.Theta(3);
g.A_eps = eye(3) - [0 -z y; z 0 -x; -y x 0];
g.Seeds = options.Seeds;
g.ARWReference = 0.005*pi/180/60;
g.RRWReference = (0.005*pi/180/3600)/sqrt(3600);
g.BiasSigma = (0.2/3)*pi/180/3600;
g.ScaleSigma = 200e-6/3;
g.NonorthogonalityBound = 175e-6;
g.Range = 60*pi/180;
g.ARW = double(options.ARW)*g.ARWReference;
g.Sigma_b = double(options.RRW)*g.RRWReference;
g.b0 = fixedDraw(options.EnableBias, options.Bias0, g.Seeds(1), g.BiasSigma, false);
g.s = fixedDraw(options.EnableScale, options.Scale, g.Seeds(2), g.ScaleSigma, false);
e = fixedDraw(options.EnableNonorthogonality, options.Nonorthogonality, ...
    g.Seeds(3), g.NonorthogonalityBound, true);
g.e = e;
g.G = diag(1+g.s);
g.O = [1 0 0; e(1) 1 0; e(2) e(3) 1];
g.Quantize = options.Quantize;
g.QuantizationStep = options.QuantizationStep;
% The eager Switch requires a legal interval on the bypassed branch.
g.QuantizerInterval = 1;
if g.Quantize
    g.QuantizerInterval = g.QuantizationStep;
end
Sensors.Gyro = g;
end

function value = fixedDraw(enabled, override, seed, scale, uniform)
if ~isempty(override)
    validateattributes(override,{'double'},{'size',[3 1],'real','finite'});
end
if ~enabled
    value = zeros(3,1);
elseif ~isempty(override)
    value = override;
else
    stream = RandStream('mt19937ar','Seed',seed);
    if uniform
        value = scale*(2*rand(stream,3,1)-1);
    else
        value = scale*randn(stream,3,1);
    end
end
end
