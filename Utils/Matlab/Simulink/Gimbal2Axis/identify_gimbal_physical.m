function result = identify_gimbal_physical(axisName,estimationRuns,validationRuns,Kt)
% 双轴逐轴辨识。每组可为原始遥测表、CSV 路径或由它们组成的 cell 数组。
% 假定底盘静止、另一轴不动。Kt 是电机转矩常数，单位 N·m/A。
arguments
    axisName (1,1) string {mustBeMember(axisName,["Yaw","Pitch"])}
    estimationRuns
    validationRuns
    Kt (1,1) double {mustBePositive,mustBeFinite} = 0.741
end
hasGravity = axisName == "Pitch";
a = prepare(estimationRuns,axisName,Kt);
b = prepare(validationRuns,axisName,Kt);
assert(~isequal(a,b),'辨识和验证必须来自独立采集。');
p = fitModel(a,hasGravity);
q = fitModel(b,hasGravity);

[forward,forwardCondition] = score(b,p,hasGravity);
[reverse,reverseCondition] = score(a,q,hasGravity);
drift = abs(p.b0-q.b0)/mean([p.b0,q.b0]);
span = [min(a.maxSpeed,b.maxSpeed),max(a.minSpeed,b.minSpeed)];
reliable = forward >= 50 && reverse >= 50 && drift <= 0.30 && ...
    max([p.condition,q.condition,forwardCondition,reverseCondition]) <= 100 && ...
    p.polarity == q.polarity && p.currentGain*q.currentGain > 0 && ...
    all([p.b0,q.b0] >= 10 & [p.b0,q.b0] <= 2000) && ...
    span(1) >= 2*max(p.vs,q.vs) && span(2) <= 0.5*min(p.vs,q.vs) && ...
    all(rad2deg([p.vs,q.vs]) > 0.51 & rad2deg([p.vs,q.vs]) < 29.9) && ...
    abs(log(p.vs/q.vs)) <= log(2) && ...
    sameScale(p.fc,q.fc) && sameScale(p.fs,q.fs) && ...
    all([p.fs-p.fc,q.fs-q.fc] > 0.05*[p.fs,q.fs]);
torquePerCommand = Kt*abs(p.currentGain);
gravity = p.coeffs(6:end);
result = struct('Reliable',reliable,'RecommendedB0_rad_s2_per_command',NaN, ...
    'EstimationB0',p.b0,'ValidationB0',q.b0, ...
    'J_kg_m2',p.J,'B_Nm_s_rad',p.B,'Fc_Nm',p.fc,'Fs_Nm',p.fs, ...
    'Stribeck_deg_s',rad2deg(p.vs),'Current_A_per_command',abs(p.currentGain), ...
    'CommandPolarity',p.polarity*sign(p.currentGain), ...
    'Bias_Nm',p.coeffs(5),'GravitySinCos_Nm',gravity.', ...
    'EstimationOnValidationFit_pct',forward,'ValidationOnEstimationFit_pct',reverse, ...
    'Condition',max([p.condition,q.condition,forwardCondition,reverseCondition]), ...
    'AdaptiveSeed',[]);
if reliable
    if result.CommandPolarity > 0
        result.RecommendedB0_rad_s2_per_command = p.b0;
    end
    if result.CommandPolarity > 0 && p.fs/torquePerCommand <= 0.10 && p.B/p.J <= 100
        % 前四项可填入 AFPARAM，学习率和上限按实际工况另行整定。
        result.AdaptiveSeed = [p.fs/torquePerCommand,p.fc/torquePerCommand, ...
            rad2deg(p.vs),p.B/p.J];
    end
end
end

function ok = sameScale(x,y)
ok = abs(x-y) <= 0.40*max([x,y,eps]);
end

function data = prepare(runs,axisName,Kt)
if ~iscell(runs), runs = {runs}; end
rates = []; angles = []; weights = []; ids = [];
steps = []; amperes = []; commands = [];
for k = 1:numel(runs)
    d = runs{k};
    if ~istable(d), d = readtable(d); end
    names = ["McuTime_s",axisName+"Feedback_deg",axisName+"Rate_deg_s", ...
        axisName+"ActualCurrent_A",axisName+"Output","Phase"];
    assert(all(ismember(names,string(d.Properties.VariableNames))), ...
        '需要 MCU 时间、角度、角速度、反馈电流、最终指令和 Phase 列。');
    t = d.(names(1)); angle = deg2rad(d.(names(2)));
    w = deg2rad(d.(names(3))); current = d.(names(4)); u = d.(names(5));
    phase = string(d.Phase);
    valid = all(isfinite([t,angle,w,current,u]),2) & abs(u) < 1 & ...
        ~ismissing(phase) & phase ~= "baseline" & phase ~= "recovery";
    flags = intersect(["StopReason","PitchProtect","PitchLimitActive"], ...
        string(d.Properties.VariableNames));
    for field = flags
        valid = valid & d.(field) == 0;
    end
    if ismember('Enable',d.Properties.VariableNames), valid = valid & d.Enable ~= 0; end
    dt = diff(t);
    assert(~any(dt < 0) && any(isfinite(dt) & dt > 0),'MCU 时间必须单调。');
    gap = min(0.10,3*median(dt(isfinite(dt) & dt>0)));
    first = 1;
    for last = 2:height(d)
        if ~valid(last-1) || ~valid(last) || phase(last) ~= phase(last-1) || ...
                dt(last-1) > gap || ~isfinite(dt(last-1)) || ...
                sign(w(last)) ~= sign(w(last-1)) || ...
                min(abs(w([last-1,last]))) < deg2rad(0.15)
            first = last;
            continue
        end
        if t(last)-t(first) < 0.06, continue; end
        q = first:last;
        h = diff(t(q))/2;
        quadrature = [h;0]+[0;h];
        row = numel(steps)+1;
        ids = [ids;repmat(row,numel(q),1)]; %#ok<AGROW>
        rates = [rates;w(q)]; %#ok<AGROW>
        angles = [angles;angle(q)]; %#ok<AGROW>
        weights = [weights;quadrature]; %#ok<AGROW>
        steps(row,1) = w(last)-w(first); %#ok<AGROW>
        amperes(row,1) = sum(current(q).*quadrature); %#ok<AGROW>
        commands(row,1) = sum(u(q).*quadrature); %#ok<AGROW>
        first = last;
    end
end
assert(numel(steps) >= 24 && any(rates>0) && any(rates<0), ...
    '需要更多双向运动窗口。请加入不同速度和姿态的数据。');
duration = accumarray(ids,weights);
scaling = [commands./duration,ones(size(duration))]\(amperes./duration);
assert(isfinite(scaling(1)) && abs(scaling(1)) >= 0.25 && abs(scaling(1)) <= 6, ...
    '反馈电流和指令的标度异常，请检查电流符号、量纲或有效激励。');
data = struct('w',rates,'angle',angles,'weights',weights,'id',ids, ...
    'dw',steps,'torque',Kt*amperes,'torqueGain',Kt*abs(scaling(1)), ...
    'currentGain',scaling(1),'maxSpeed',max(abs(rates)),'minSpeed',min(abs(rates)), ...
    'duration',duration);
end

function model = fitModel(d,hasGravity)
fixed = fixedFeatures(d,hasGravity);
bounds = log(deg2rad([0.5,30]));
grid = linspace(bounds(1),bounds(2),35);
bestLoss = inf;
for polarity = [-1,1]
    objective = @(x) residual(d,fixed,exp(x),polarity);
    [~,k] = min(arrayfun(objective,grid));
    [x,loss] = fminbnd(objective,grid(max(1,k-1)),grid(min(numel(grid),k+1)));
    if loss < bestLoss
        bestLoss = loss;
        vs = exp(x);
        [~,coeffs,condition] = residual(d,fixed,vs,polarity);
        model = struct('coeffs',coeffs,'condition',condition,'vs',vs, ...
            'J',coeffs(1),'B',coeffs(2),'fc',coeffs(3),'fs',sum(coeffs(3:4)), ...
            'b0',d.torqueGain/coeffs(1),'polarity',polarity,'currentGain',d.currentGain);
    end
end
assert(isfinite(bestLoss) && model.J > 0,'无法获得可辨识的正惯量模型。');
end

function A = fixedFeatures(d,hasGravity)
integrate = @(v) accumarray(d.id,d.weights.*v);
A = [d.dw,integrate(d.w),integrate(sign(d.w)),d.duration];
if hasGravity
    A = [A,integrate(sin(d.angle)),integrate(cos(d.angle))];
end
end

function X = features(d,A,vs)
stribeck = accumarray(d.id,d.weights.*sign(d.w).*exp(-(d.w/vs).^2));
X = [A(:,1:3),stribeck,A(:,4:end)];
end

function [loss,p,condition] = residual(d,A,vs,polarity)
X = features(d,A,vs);
scale = vecnorm(X);
Z = X./max(scale,eps);
condition = cond(Z);
p = NaN(size(X,2),1);
if ~isfinite(condition) || condition > 1e5
    loss = inf;
    return
end
% 投影掉可带符号的偏置与重力，约束 J、B、Fc、Fs-Fc 非负。
[Q,R] = qr(Z(:,5:end),0);
P = Z(:,1:4);
y = polarity*d.torque;
z = lsqnonneg(P-Q*(Q'*P),y-Q*(Q'*y));
p = [z;R\(Q'*(y-P*z))]./scale.';
loss = norm(y-X*p)^2;
if p(1) <= eps, loss = inf; end
end

function [fit,condition] = score(d,model,hasGravity)
X = features(d,fixedFeatures(d,hasGravity),model.vs);
prediction = (model.polarity*d.torque-X(:,2:end)*model.coeffs(2:end))/model.J;
fit = 100*(1-norm(d.dw-prediction)/max(norm(d.dw-mean(d.dw)),eps));
condition = cond(X./max(vecnorm(X),eps));
end
