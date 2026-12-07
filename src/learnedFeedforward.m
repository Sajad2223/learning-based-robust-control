function uff = learnedFeedforward(r, rdot, rddot, theta, enabled)
%LEARNEDFEEDFORWARD Nominal inverse feedforward from learned qLPV parameters.

if nargin < 5, enabled = true; end
if ~enabled
    uff = zeros(size(r));
    return;
end
theta = theta(:);
theta4 = theta(4);
if abs(theta4) < 1e-6
    theta4 = sign(theta4 + eps) * 1e-6;
end
k0_over_b = -theta(1) / theta4;
k3_over_b = -theta(2) / theta4;
c_over_b  = -theta(3) / theta4;
m_over_b  = 1 / theta4;
uff = m_over_b .* rddot + c_over_b .* rdot + k0_over_b .* r + k3_over_b .* r.^3;
end
