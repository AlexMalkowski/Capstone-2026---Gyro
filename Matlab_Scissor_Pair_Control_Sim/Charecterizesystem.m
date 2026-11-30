d  = readmatrix('step.csv', 'NumHeaderLines', 0);   % delete the # lines first
t  = d(:,1)*1e-6;  th = d(:,2);  V = d(:,3);
i0 = find(V ~= 0, 1);
ts = t(i0:end) - t(i0);
ths = th(i0:end) - th(i0);
Vs = V(i0);

% angle response of K/(s(tau s+1)): theta = Kw*Vs*(t - tau*(1-exp(-t/tau)))
model = @(p,t) p(1)*(t - p(2)*(1 - exp(-t/p(2))));   % p = [w_ss, tau]
p = lsqcurvefit(model, [10, 0.1], ts, ths);
w_ss = p(1);   tau = p(2);   K = w_ss/Vs;           % K in rad/s per volt
plot(ts, ths, ts, model(p, ts)); legend('data','fit');