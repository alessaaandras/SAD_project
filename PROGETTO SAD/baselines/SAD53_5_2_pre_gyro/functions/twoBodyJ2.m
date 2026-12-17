% This function solves the 2 body problem by introducing the factor J2,
% which takes into account for the flattening Earth
function dy = twoBodyJ2(~,y,mu,RE,J2)

r = y(1:3);
v = y(4:6);

rnorm = norm(r);

a2B = -mu/rnorm^3*r;

factor = 1.5*J2*mu*RE^2/rnorm^5;
z2_r2 = (r(3)/rnorm)^2;

aJ2 = factor*[
    r(1)*(5*z2_r2-1);
    r(2)*(5*z2_r2-1);
    r(3)*(5*z2_r2-3)
    ];

dy = [v;a2B+aJ2];

end
