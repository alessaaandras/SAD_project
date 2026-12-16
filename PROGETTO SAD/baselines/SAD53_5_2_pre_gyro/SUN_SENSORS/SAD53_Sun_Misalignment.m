function sun = SAD53_Sun_Misalignment(sun,options)
% Body -> real Sun Sensor DCMs for fixed installation rotations.
% Columns of epsilon_rad are expressed in the five nominal sensor frames.
defaults = struct('enable',false,'sigma_rad',deg2rad(0.2/3), ...
    'seed',301:305,'override_rad',[]);
if ~isstruct(options) || ~isscalar(options)
    error('SAD53:SunMisalignment:Options','Options must be a scalar struct.');
end
fields = fieldnames(options);
for field = reshape(fields,1,[])
    if ~isfield(defaults,field{1})
        error('SAD53:SunMisalignment:UnknownOption','Unknown option: %s.',field{1});
    end
    defaults.(field{1}) = options.(field{1});
end
options = defaults;
if ~isscalar(options.enable) || ~(islogical(options.enable) || ...
        (isnumeric(options.enable) && isreal(options.enable) && ismember(options.enable,[0 1])))
    error('SAD53:SunMisalignment:Enable','Enable must be a scalar logical or 0/1.');
end
options.enable = logical(options.enable);
sigma = options.sigma_rad;
if ~isnumeric(sigma) || ~isreal(sigma) || ~isscalar(sigma) || ~isfinite(sigma) || sigma<0
    error('SAD53:SunMisalignment:Sigma','Sigma must be a finite nonnegative scalar in radians.');
end
options.sigma_rad = full(double(sigma));
seed = options.seed;
if ~isnumeric(seed) || ~isreal(seed) || ~isvector(seed) || numel(seed)~=5 || ...
        any(~isfinite(seed) | seed<0 | seed>2^32-1 | seed~=fix(seed)) || numel(unique(seed))~=5
    error('SAD53:SunMisalignment:Seed','Supply five distinct integer seeds in [0, 2^32-1].');
end
options.seed = full(reshape(double(seed),1,5));
override = options.override_rad;
if ~isnumeric(override) || ~isreal(override) || ...
        ~(isequal(size(override),[0 0]) || isequal(size(override),[3 5])) || ...
        any(~isfinite(override),'all')
    error('SAD53:SunMisalignment:Override','Override must be [] or a finite real 3-by-5 matrix in radians.');
end
options.override_rad = full(double(override));

epsilon = zeros(3,5);
if options.enable
    if ~isempty(options.override_rad)
        epsilon = options.override_rad;
    elseif options.sigma_rad>0
        for i = 1:5
            stream = RandStream('mt19937ar','Seed',options.seed(i));
            epsilon(:,i) = options.sigma_rad*randn(stream,3,1);
        end
    end
end

sun.A_mis = repmat(eye(3),1,1,5);
sun.A_SB_real = sun.A_SB;
for i = find(any(epsilon~=0,1))
    phi = norm(epsilon(:,i));
    if ~isfinite(phi)
        error('SAD53:SunMisalignment:Angle','Rotation magnitude is outside the finite numeric range.');
    end
    if phi==0
        continue;
    end
    axis = epsilon(:,i)/phi;
    skew = [0 -axis(3) axis(2);axis(3) 0 -axis(1);-axis(2) axis(1) 0];
    % 2*sin(phi/2)^2 evaluates 1-cos(phi) without cancellation near zero.
    A_mis = cos(phi)*eye(3) + 2*sin(phi/2)^2*(axis*axis') - sin(phi)*skew;
    sun.A_mis(:,:,i) = A_mis;
    sun.A_SB_real(:,:,i) = A_mis*sun.A_SB(:,:,i);
end
options.generator = 'mt19937ar';
options.epsilon_rad = epsilon;
sun.misalignment = options;
end
