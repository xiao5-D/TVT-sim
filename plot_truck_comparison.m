%% 读取仿真结果
% 先运行 run_truck_sim_all.m，仿真结束后再运行本文件。
% 修改某张图时，先运行本节，再运行该图对应的 %% 小节。
if ~exist('out_apf_single', 'var') || ~exist('out_apf_dual', 'var') || ~exist('out_velocity', 'var')
    error('请先运行 run_truck_sim_all.m，得到三组仿真结果后再运行本文件。');
end

tS = out_apf_single.tout;
tD = out_apf_dual.tout_apf_dual;
tV = out_velocity.tout;
timeRange = [0, min([tS(end), tD(end), tV(end)])];

% 三种方法按参考 fig_main.m 的顺序和名称排列。
methodS = 'Traditional Artificial Potential Field Method';
methodD = 'Dual-region based Artificial Potential Field Method';
methodV = 'The Proposed Method';

c1 = [0.00, 0.45, 0.74];
c2 = [0.85, 0.33, 0.10];
c3 = [0.93, 0.69, 0.13];
lw = 1.5;
truckLabels = {'Vehicle 1', 'Vehicle 2', 'Vehicle 3'};

% 单区域 APF 的合向量由模型直接记录。
logS = out_apf_single.comparisonSignals;
eiaS = [vecnorm(loggedValues(logS, 'external', 1, tS), 2, 2), ...
        vecnorm(loggedValues(logS, 'external', 2, tS), 2, 2), ...
        vecnorm(loggedValues(logS, 'external', 3, tS), 2, 2)];
eiaD = dualAvoidanceNorms(out_apf_dual.comparisonSignals, tD);
[eiaV, partsV] = dualAvoidanceNorms(out_velocity.comparisonSignals, tV);

%% 图 1 三种方法的距离对比
% 单区域 APF 的避障圆心由挂车位置计算。用模型记录的圆心计算距离。
center1 = circleXY(logS, 1, tS);
center2 = circleXY(logS, 2, tS);
center3 = circleXY(logS, 3, tS);
dis12_S_APF = vecnorm(center1-center2, 2, 2);
dis23_S_APF = vecnorm(center2-center3, 2, 2);
dis13_S_APF = vecnorm(center1-center3, 2, 2);
dis1_S_APF = obstacleDistance(center1, obstacleCenters);
dis2_S_APF = obstacleDistance(center2, obstacleCenters);
dis3_S_APF = obstacleDistance(center3, obstacleCenters);

% 两种双区域方法均输出牵引车前后轴中点之间及其到障碍物的距离。
% 挂车避障中心统一位于挂车车轴，两个中心由 comparisonSignals 记录。
dis12_D_APF = out_apf_dual.dis12_apf_dual;
dis23_D_APF = out_apf_dual.dis23_apf_dual;
dis13_D_APF = out_apf_dual.dis13_apf_dual;
dis1_D_APF = out_apf_dual.dis1_apf_dual;
dis2_D_APF = out_apf_dual.dis2_apf_dual;
dis3_D_APF = out_apf_dual.dis3_apf_dual;
dis12 = out_velocity.dis12;
dis23 = out_velocity.dis23;
dis13 = out_velocity.dis13;
dis1 = out_velocity.dis1;
dis2 = out_velocity.dis2;
dis3 = out_velocity.dis3;

% 设置参考线和显示范围
% RR 为检测半径，rrm 为车间安全距离，rr 为车障安全距离。
% 两种双区域方法的参考线取牵引车对应阈值，与上面的距离输出一致。
tEnd = max([tS(end), tD(end), tV(end)]);
XX = unique([0:4:tEnd, tEnd]);
RR_S = singleAPF.R * ones(size(XX));
rrm_S = (2*singleAPF.apfVehicleRadius + singleAPF.apfSafetyMargin) * ones(size(XX));
rr_S = (singleAPF.apfVehicleRadius + singleAPF.apfObstacleRadius + singleAPF.apfSafetyMargin) * ones(size(XX));
RR_D = dualAPF.R * ones(size(XX));
rrm_D = dualAPF.rm_on_on * ones(size(XX));
rr_D = dualAPF.r * ones(size(XX));
RR_V = velocity.R * ones(size(XX));
rrm_V = velocity.rm_on_on * ones(size(XX));
rr_V = velocity.r * ones(size(XX));

% 三组距离主图用同一纵轴，按曲线与参考线的最大值留少量余量。
distanceMax = max([dis12_S_APF; dis23_S_APF; dis13_S_APF; dis1_S_APF; dis2_S_APF; dis3_S_APF; ...
    dis12_D_APF; dis23_D_APF; dis13_D_APF; dis1_D_APF; dis2_D_APF; dis3_D_APF; ...
    dis12; dis23; dis13; dis1; dis2; dis3; RR_S(1); RR_D(1); RR_V(1); ...
    rrm_S(1); rrm_D(1); rrm_V(1); rr_S(1); rr_D(1); rr_V(1)]);
distanceTop = max(1, 1.035*distanceMax);

detectionColor = [0.4660, 0.6740, 0.1880];
safetyColor = [0.6350, 0.0780, 0.1840];

fig1 = figure(1);
clf;
set(fig1, 'Name', 'Distance comparison', 'Color', 'w', 'Position', [80 60 1000 900]);
tl1 = tiledlayout(3, 1, 'TileSpacing', 'Compact', 'Padding', 'Compact');
h = gobjects(1, 9);

% 单区域 APF
nexttile(1);
hold on;
h(1) = plot(tS, dis12_S_APF, '-', 'LineWidth', 1.5, 'Color', c1);
h(2) = plot(tS, dis23_S_APF, '-', 'LineWidth', 1.5, 'Color', c2);
h(3) = plot(tS, dis13_S_APF, '-', 'LineWidth', 1.5, 'Color', c3);
h(4) = plot(tS, dis1_S_APF, '-.', 'LineWidth', 1.5, 'Color', c1);
h(5) = plot(tS, dis2_S_APF, '-.', 'LineWidth', 1.5, 'Color', c2);
h(6) = plot(tS, dis3_S_APF, '-.', 'LineWidth', 1.5, 'Color', c3);
h(7) = plot(XX, RR_S, '-+', 'LineWidth', 1.2, 'Color', detectionColor);
h(8) = plot(XX, rrm_S, '-x', 'LineWidth', 1.2, 'Color', safetyColor);
h(9) = plot(XX, rr_S, '-*', 'LineWidth', 1.2, 'Color', safetyColor);
axis([0 tEnd 0 distanceTop]);
title(methodS, 'FontSize', 10);
ylabel('Distance [m]');
grid off;
box on;

% 双区域 APF
nexttile(2);
hold on;
plot(tD, dis12_D_APF, '-', 'LineWidth', 1.5, 'Color', c1);
plot(tD, dis23_D_APF, '-', 'LineWidth', 1.5, 'Color', c2);
plot(tD, dis13_D_APF, '-', 'LineWidth', 1.5, 'Color', c3);
plot(tD, dis1_D_APF, '-.', 'LineWidth', 1.5, 'Color', c1);
plot(tD, dis2_D_APF, '-.', 'LineWidth', 1.5, 'Color', c2);
plot(tD, dis3_D_APF, '-.', 'LineWidth', 1.5, 'Color', c3);
plot(XX, RR_D, '-+', 'LineWidth', 1.2, 'Color', detectionColor);
plot(XX, rrm_D, '-x', 'LineWidth', 1.2, 'Color', safetyColor);
plot(XX, rr_D, '-*', 'LineWidth', 1.2, 'Color', safetyColor);
axis([0 tEnd 0 distanceTop]);
title(methodD, 'FontSize', 10);
ylabel('Distance [m]');
grid off;
box on;

% 带速度信息的双区域避障
nexttile(3);
hold on;
plot(tV, dis12, '-', 'LineWidth', 1.5, 'Color', c1);
plot(tV, dis23, '-', 'LineWidth', 1.5, 'Color', c2);
plot(tV, dis13, '-', 'LineWidth', 1.5, 'Color', c3);
plot(tV, dis1, '-.', 'LineWidth', 1.5, 'Color', c1);
plot(tV, dis2, '-.', 'LineWidth', 1.5, 'Color', c2);
plot(tV, dis3, '-.', 'LineWidth', 1.5, 'Color', c3);
plot(XX, RR_V, '-+', 'LineWidth', 1.2, 'Color', detectionColor);
plot(XX, rrm_V, '-x', 'LineWidth', 1.2, 'Color', safetyColor);
plot(XX, rr_V, '-*', 'LineWidth', 1.2, 'Color', safetyColor);
axis([0 tEnd 0 distanceTop]);
title(methodV, 'FontSize', 10);
ylabel('Distance [m]');
xlabel('Time [s]');
grid off;
box on;

lg = legend(h, {'Distance between vehicles 1 and 2', 'Distance between vehicles 2 and 3', ...
    'Distance between vehicles 1 and 3', 'Vehicle 1 to nearest obstacle', ...
    'Vehicle 2 to nearest obstacle', 'Vehicle 3 to nearest obstacle', ...
    'Detection radius', 'Safety distance (vehicle–vehicle)', ...
    'Safety distance (vehicle–obstacle)'}, 'FontSize', 8, 'NumColumns', 3);
lg.Layout.Tile = 'north';

% 速度法的两个局部放大图。Position 控制位置，axis 控制显示范围。
axes('Parent', fig1, 'Position', [0.14 0.128 0.22 0.10]);
hold on;
plot(tV, dis1, '-.', 'LineWidth', 1.5, 'Color', c1);
plot(tV, dis2, '-.', 'LineWidth', 1.5, 'Color', c2);
plot(tV, dis3, '-.', 'LineWidth', 1.5, 'Color', c3);
plot(XX, rrm_V, '-x', 'LineWidth', 1.2, 'Color', safetyColor);
plot(XX, rr_V, '-*', 'LineWidth', 1.2, 'Color', safetyColor);
% 左窗放大车障距离；纵轴包含实际曲线和两条安全参考线。
zoomObs = tV >= 38 & tV <= 44;
zoomObsValues = [dis1(zoomObs); dis2(zoomObs); dis3(zoomObs); rrm_V(1); rr_V(1)];
axis([38 44 max(0, min(zoomObsValues)-0.35) max(zoomObsValues)+0.35]);
title('38–44 s', 'FontSize', 8);
set(gca, 'FontSize', 8);
grid off;
box on;

axes('Parent', fig1, 'Position', [0.69 0.128 0.22 0.10]);
hold on;
plot(tV, dis12, '-', 'LineWidth', 1.5, 'Color', c1);
plot(tV, dis23, '-', 'LineWidth', 1.5, 'Color', c2);
plot(tV, dis13, '-', 'LineWidth', 1.5, 'Color', c3);
plot(tV, dis1, '-.', 'LineWidth', 1.5, 'Color', c1);
plot(tV, dis2, '-.', 'LineWidth', 1.5, 'Color', c2);
plot(tV, dis3, '-.', 'LineWidth', 1.5, 'Color', c3);
plot(XX, rrm_V, '-x', 'LineWidth', 1.2, 'Color', safetyColor);
plot(XX, rr_V, '-*', 'LineWidth', 1.2, 'Color', safetyColor);
% 右窗同时显示车间与车障距离。
zoomAll = tV >= 48 & tV <= 54;
zoomAllValues = [dis12(zoomAll); dis23(zoomAll); dis13(zoomAll); ...
    dis1(zoomAll); dis2(zoomAll); dis3(zoomAll); rrm_V(1); rr_V(1)];
axis([48 54 max(0, min(zoomAllValues)-0.35) max(zoomAllValues)+0.5]);
title('48–54 s', 'FontSize', 8);
set(gca, 'FontSize', 8);
grid off;
box on;

%% 图 2 速度、转向角、航向角、铰接角
figure(2);
clf;
set(gcf, 'Name', 'Vehicle states', 'Color', 'w', 'Position', [40 60 1320 860]);
tl2 = tiledlayout(4, 3, 'TileSpacing', 'Compact', 'Padding', 'Compact');

% 同一行三种方法共用坐标范围和刻度，纵轴按三组曲线一起确定。
stateAxes = gobjects(1, 12);
h = gobjects(1, 3);
% 单区域 APF · 速度
stateAxes(1) = nexttile(1);
hold on;
h(1) = plot(tS, out_apf_single.v1_APF, '-', 'Color', c1, 'LineWidth', lw);
h(2) = plot(tS, out_apf_single.v2_APF, '--', 'Color', c2, 'LineWidth', lw);
h(3) = plot(tS, out_apf_single.v3_APF, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
ylabel('Speed [m/s]');
title(methodS, 'FontSize', 10);
grid off;
box on;

% 双区域 APF · 速度
stateAxes(2) = nexttile(2);
hold on;
plot(tD, out_apf_dual.v1_apf_dual, '-', 'Color', c1, 'LineWidth', lw);
plot(tD, out_apf_dual.v2_apf_dual, '--', 'Color', c2, 'LineWidth', lw);
plot(tD, out_apf_dual.v3_apf_dual, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
title(methodD, 'FontSize', 10);
grid off;
box on;

% 带速度信息的双区域避障 · 速度
stateAxes(3) = nexttile(3);
hold on;
plot(tV, out_velocity.v1, '-', 'Color', c1, 'LineWidth', lw);
plot(tV, out_velocity.v2, '--', 'Color', c2, 'LineWidth', lw);
plot(tV, out_velocity.v3, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
title(methodV, 'FontSize', 10);
grid off;
box on;

% 单区域 APF · 转向角
stateAxes(4) = nexttile(4);
hold on;
plot(tS, out_apf_single.phi1_APF, '-', 'Color', c1, 'LineWidth', lw);
plot(tS, out_apf_single.phi2_APF, '--', 'Color', c2, 'LineWidth', lw);
plot(tS, out_apf_single.phi3_APF, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
ylabel('Steering Angle [rad]');
grid off;
box on;

% 双区域 APF · 转向角
stateAxes(5) = nexttile(5);
hold on;
plot(tD, out_apf_dual.phi1_apf_dual, '-', 'Color', c1, 'LineWidth', lw);
plot(tD, out_apf_dual.phi2_apf_dual, '--', 'Color', c2, 'LineWidth', lw);
plot(tD, out_apf_dual.phi3_apf_dual, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
grid off;
box on;

% 带速度信息的双区域避障 · 转向角
stateAxes(6) = nexttile(6);
hold on;
plot(tV, out_velocity.phi1, '-', 'Color', c1, 'LineWidth', lw);
plot(tV, out_velocity.phi2, '--', 'Color', c2, 'LineWidth', lw);
plot(tV, out_velocity.phi3, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
grid off;
box on;

% 单区域 APF · 航向角
stateAxes(7) = nexttile(7);
hold on;
plot(tS, out_apf_single.theta1_APF, '-', 'Color', c1, 'LineWidth', lw);
plot(tS, out_apf_single.theta2_APF, '--', 'Color', c2, 'LineWidth', lw);
plot(tS, out_apf_single.theta3_APF, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
ylabel('Orientation Angle [rad]');
grid off;
box on;

% 双区域 APF · 航向角
stateAxes(8) = nexttile(8);
hold on;
plot(tD, out_apf_dual.theta1_apf_dual, '-', 'Color', c1, 'LineWidth', lw);
plot(tD, out_apf_dual.theta2_apf_dual, '--', 'Color', c2, 'LineWidth', lw);
plot(tD, out_apf_dual.theta3_apf_dual, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
grid off;
box on;

% 带速度信息的双区域避障 · 航向角
stateAxes(9) = nexttile(9);
hold on;
plot(tV, out_velocity.theta1, '-', 'Color', c1, 'LineWidth', lw);
plot(tV, out_velocity.theta2, '--', 'Color', c2, 'LineWidth', lw);
plot(tV, out_velocity.theta3, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
grid off;
box on;

% 单区域 APF · 铰接角
stateAxes(10) = nexttile(10);
hold on;
plot(tS, out_apf_single.beta1_APF, '-', 'Color', c1, 'LineWidth', lw);
plot(tS, out_apf_single.beta2_APF, '--', 'Color', c2, 'LineWidth', lw);
plot(tS, out_apf_single.beta3_APF, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
ylabel('Articulation Angle [rad]');
grid off;
box on;

% 双区域 APF · 铰接角
stateAxes(11) = nexttile(11);
hold on;
plot(tD, out_apf_dual.beta1_apf_dual, '-', 'Color', c1, 'LineWidth', lw);
plot(tD, out_apf_dual.beta2_apf_dual, '--', 'Color', c2, 'LineWidth', lw);
plot(tD, out_apf_dual.beta3_apf_dual, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
grid off;
box on;

% 带速度信息的双区域避障 · 铰接角
stateAxes(12) = nexttile(12);
hold on;
plot(tV, out_velocity.beta1, '-', 'Color', c1, 'LineWidth', lw);
plot(tV, out_velocity.beta2, '--', 'Color', c2, 'LineWidth', lw);
plot(tV, out_velocity.beta3, ':', 'Color', c3, 'LineWidth', lw);
axis padded;
xlim(timeRange);
grid off;
box on;

xlabel(tl2, 'Time [s]');
lg2 = legend(h, truckLabels, 'NumColumns', 3, 'FontSize', 8, 'Box', 'off');
lg2.Layout.Tile = 'north';

% 每三幅图为一行，用三组数据范围的并集确定纵轴。
drawnow;
for rowStart = 1:3:numel(stateAxes)
    rowAxes = stateAxes(rowStart:rowStart+2);
    yLimits = vertcat(rowAxes.YLim);
    set(rowAxes, 'XLim', timeRange, ...
        'YLim', [min(yLimits(:,1)), max(yLimits(:,2))]);
    drawnow;
    set(rowAxes, 'XTick', rowAxes(1).XTick, 'YTick', rowAxes(1).YTick);
end

%% 图 3 带速度信息方法的避障分量范数
figure(3);
clf;
set(gcf, 'Name', 'Velocity-method avoidance contributions', 'Color', 'w', 'Position', [40 60 1000 740]);
tl3 = tiledlayout(3, 1, 'TileSpacing', 'Compact', 'Padding', 'Compact');
% title(tl3, methodV, 'FontSize', 11);
partsTop = max(1, 1.05*max(partsV(:)));

% 1 号车对其余两辆车和静态障碍物的避障分量
nexttile(1);
hold on;
plot(tV, partsV(:,1,1), '-', 'Color', c1, 'LineWidth', lw);
plot(tV, partsV(:,2,1), '--', 'Color', c2, 'LineWidth', lw);
plot(tV, partsV(:,3,1), ':', 'Color', c3, 'LineWidth', lw);
xlim(timeRange);
ylim([0 partsTop]);
ylabel('Avoidance vector norm');
title('Vehicle 1', 'FontSize', 10);
legend('Vehicle 2', 'Vehicle 3', 'Obstacles', 'Location', 'northeast', 'NumColumns', 3);
grid off;
box on;

% 2 号车对其余两辆车和静态障碍物的避障分量
nexttile(2);
hold on;
plot(tV, partsV(:,1,2), '-', 'Color', c1, 'LineWidth', lw);
plot(tV, partsV(:,2,2), '--', 'Color', c2, 'LineWidth', lw);
plot(tV, partsV(:,3,2), ':', 'Color', c3, 'LineWidth', lw);
xlim(timeRange);
ylim([0 partsTop]);
ylabel('Avoidance vector norm');
title('Vehicle 2', 'FontSize', 10);
legend('Vehicle 1', 'Vehicle 3', 'Obstacles', 'Location', 'northeast', 'NumColumns', 3);
grid off;
box on;

% 3 号车对其余两辆车和静态障碍物的避障分量
nexttile(3);
hold on;
plot(tV, partsV(:,1,3), '-', 'Color', c1, 'LineWidth', lw);
plot(tV, partsV(:,2,3), '--', 'Color', c2, 'LineWidth', lw);
plot(tV, partsV(:,3,3), ':', 'Color', c3, 'LineWidth', lw);
xlim(timeRange);
ylim([0 partsTop]);
ylabel('Avoidance vector norm');
title('Vehicle 3', 'FontSize', 10);
legend('Vehicle 1', 'Vehicle 2', 'Obstacles', 'Location', 'northeast', 'NumColumns', 3);
grid off;
box on;

xlabel(tl3, 'Time [s]');

%% 图 4 三种方法的外部避障合向量范数
fig4 = figure(4);
clf;
set(gcf, 'Name', 'External avoidance norm', 'Color', 'w', 'Position', [40 60 1000 740]);
tl4 = tiledlayout(3, 1, 'TileSpacing', 'Compact', 'Padding', 'Compact');

h = gobjects(1, 3);
% 单区域 APF
nexttile(1);
hold on;
h(1) = plot(tS, eiaS(:,1), '-', 'Color', c1, 'LineWidth', lw);
h(2) = plot(tS, eiaS(:,2), '--', 'Color', c2, 'LineWidth', lw);
h(3) = plot(tS, eiaS(:,3), ':', 'Color', c3, 'LineWidth', lw);
xlim(timeRange);
ylim([0 max(1, 1.06*max(eiaS(:)))]);
ylabel('Avoidance vector norm');
title(methodS, 'FontSize', 10);
grid off;
box on;

% 双区域 APF
nexttile(2);
hold on;
plot(tD, eiaD(:,1), '-', 'Color', c1, 'LineWidth', lw);
plot(tD, eiaD(:,2), '--', 'Color', c2, 'LineWidth', lw);
plot(tD, eiaD(:,3), ':', 'Color', c3, 'LineWidth', lw);
xlim(timeRange);
ylim([0 max(1, 1.06*max(eiaD(:)))]);
ylabel('Avoidance vector norm');
title(methodD, 'FontSize', 10);
grid off;
box on;

% 带速度信息的双区域避障
nexttile(3);
hold on;
plot(tV, eiaV(:,1), '-', 'Color', c1, 'LineWidth', lw);
plot(tV, eiaV(:,2), '--', 'Color', c2, 'LineWidth', lw);
plot(tV, eiaV(:,3), ':', 'Color', c3, 'LineWidth', lw);
xlim(timeRange);
ylim([0 max(1, 1.06*max(eiaV(:)))]);
ylabel('Avoidance vector norm');
title(methodV, 'FontSize', 10);
grid off;
box on;

xlabel(tl4, 'Time [s]');
lg4 = legend(h, truckLabels, 'NumColumns', 3, 'FontSize', 8, 'Box', 'off');
lg4.Layout.Tile = 'north';

% 参考图 4 的局部放大方式。修改 Position 和 axis 即可调整。
axes('Parent', fig4, 'Position', [0.14 0.153 0.23 0.115]);
hold on;
plot(tV, eiaV(:,1), '-',  'Color', c1, 'LineWidth', lw);
plot(tV, eiaV(:,2), '--', 'Color', c2, 'LineWidth', lw);
plot(tV, eiaV(:,3), ':',  'Color', c3, 'LineWidth', lw);
zoomNorm = tV >= 70 & tV <= 90;
zoomNormData = eiaV(zoomNorm,:);
zoomNormTop = max([0.05; zoomNormData(:)]);
axis([70 90 0 1.07*zoomNormTop]);
title('70–90 s', 'FontSize', 8);
set(gca, 'FontSize', 8);
grid off;
box on;

%% 图 5 三种方法的分时轨迹
% 仅用于图 5 的视觉表示；不修改仿真 obstacleRadius 或任何避障参数。
obstacleDisplayRadius5 = 3.5;
figure(5);
clf;
set(gcf, 'Name', 'Trajectory snapshots', 'Color', 'w', ...
    'Units', 'pixels', 'Position', [40 60 1050 1370]);
% 四行对应四个时刻，三列依次对应三种方法。
tl5 = tiledlayout(4, 3, 'TileSpacing', 'Compact', 'Padding', 'Compact');

% 100 s 仿真对应 25、50、75、100 s，可在这里改成需要的时刻。
times = [0.25, 0.50, 0.75, 1.00]*timeRange(2);
truck1S = out_apf_single.truck1_APF;
truck2S = out_apf_single.truck2_APF;
truck3S = out_apf_single.truck3_APF;
truck1D = out_apf_dual.truck1_apf_dual;
truck2D = out_apf_dual.truck2_apf_dual;
truck3D = out_apf_dual.truck3_apf_dual;
truck1V = out_velocity.truck1;
truck2V = out_velocity.truck2;
truck3V = out_velocity.truck3;

% 所有分时轨迹共用空间范围，完整包含各车轨迹与障碍物外缘。
xyColumns = [1 2 7 8];
positions = [truck1S(:,xyColumns); truck2S(:,xyColumns); truck3S(:,xyColumns); ...
    truck1D(:,xyColumns); truck2D(:,xyColumns); truck3D(:,xyColumns); ...
    truck1V(:,xyColumns); truck2V(:,xyColumns); truck3V(:,xyColumns)];
xExtent = [positions(:,1); positions(:,3); ...
    obstacleCenters(:,1)-obstacleDisplayRadius5; obstacleCenters(:,1)+obstacleDisplayRadius5];
yExtent = [positions(:,2); positions(:,4); ...
    obstacleCenters(:,2)-obstacleDisplayRadius5; obstacleCenters(:,2)+obstacleDisplayRadius5];
xyRange = [floor(min(xExtent)-2), ceil(max(xExtent)+2), ...
    floor(min(yExtent)-2), ceil(max(yExtent)+2)];
alpha = linspace(0, 2*pi, 181);
obsColor = [0.82, 0.84, 0.88];
obsEdgeColor = [0.18, 0.21, 0.28];
h5 = gobjects(1, 3);

% 第 1 列 · 单区域 APF
for k = 1:4
    nexttile(3*(k-1)+1);
    hold on;
    idx = find(tS <= times(k));
    for obs = 1:size(obstacleCenters, 1)
        x = obstacleCenters(obs,1) + obstacleDisplayRadius5*cos(alpha);
        y = obstacleCenters(obs,2) + obstacleDisplayRadius5*sin(alpha);
        obstacleHandle = fill(x, y, obsColor, ...
            'EdgeColor', obsEdgeColor, 'LineWidth', 1.1);
    end

    h5(1) = plot(truck1S(idx,1), truck1S(idx,2), '-', 'Color', c1, 'LineWidth', lw);
    plot(truck1S(idx,7), truck1S(idx,8), '--', 'Color', c1, 'LineWidth', 1.0);
    plot(truck1S(idx(end),1), truck1S(idx(end),2), 'o', ...
        'Color', c1, 'MarkerFaceColor', c1, 'MarkerSize', 3);
    h5(2) = plot(truck2S(idx,1), truck2S(idx,2), '-', 'Color', c2, 'LineWidth', lw);
    plot(truck2S(idx,7), truck2S(idx,8), '--', 'Color', c2, 'LineWidth', 1.0);
    plot(truck2S(idx(end),1), truck2S(idx(end),2), 'o', ...
        'Color', c2, 'MarkerFaceColor', c2, 'MarkerSize', 3);
    h5(3) = plot(truck3S(idx,1), truck3S(idx,2), '-', 'Color', c3, 'LineWidth', lw);
    plot(truck3S(idx,7), truck3S(idx,8), '--', 'Color', c3, 'LineWidth', 1.0);
    plot(truck3S(idx(end),1), truck3S(idx(end),2), 'o', ...
        'Color', c3, 'MarkerFaceColor', c3, 'MarkerSize', 3);

    axis equal;
    axis(xyRange);
    % 数字仅显示在最左列和最下行；10 m 刻度线在所有子图保留。
    tickAxes5 = gca;
    tickValuesY5 = unique([-50:10:50, -25, 25]);
    tickLabelsX5 = repmat({''}, size(-50:10:50));
    tickLabelsY5 = repmat({''}, size(tickValuesY5));
    if k == 4
        tickValuesX5 = -50:10:50;
        for tickIndex5 = 1:numel(tickValuesX5)
            if ismember(tickValuesX5(tickIndex5), -40:20:40)
                tickLabelsX5{tickIndex5} = num2str(tickValuesX5(tickIndex5));
            end
        end
    end
    if mod(tickAxes5.Layout.Tile-1, 3) == 0
        for tickIndex5 = 1:numel(tickValuesY5)
            if ismember(tickValuesY5(tickIndex5), -50:25:50)
                tickLabelsY5{tickIndex5} = num2str(tickValuesY5(tickIndex5));
            end
        end
    end
    set(tickAxes5, 'XTick', -50:10:50, 'YTick', tickValuesY5, ...
        'XTickLabel', tickLabelsX5, 'YTickLabel', tickLabelsY5);
    if k == 4
        xlabel('X [m]');
    end
    grid off;
    box on;
    ylabel({sprintf('t = %g s', times(k)), 'Y [m]'}, 'FontSize', 8);

    if k == 1
        title({'Traditional Artificial', 'Potential Field Method'}, 'FontSize', 10);
        trailerHandle = plot(NaN, NaN, 'k--', 'LineWidth', 1.0);
        lg5 = legend([h5, trailerHandle, obstacleHandle], ...
            {'Vehicle 1 tractor', 'Vehicle 2 tractor', 'Vehicle 3 tractor', 'Trailer', 'Obstacle'}, ...
            'NumColumns', 5, 'FontSize', 8, 'Box', 'off');
        lg5.Layout.Tile = 'north';
    end
end

% 第 2 列 · 双区域 APF
for k = 1:4
    nexttile(3*(k-1)+2);
    hold on;
    idx = find(tD <= times(k));
    for obs = 1:size(obstacleCenters, 1)
        x = obstacleCenters(obs,1) + obstacleDisplayRadius5*cos(alpha);
        y = obstacleCenters(obs,2) + obstacleDisplayRadius5*sin(alpha);
        fill(x, y, obsColor, 'EdgeColor', obsEdgeColor, 'LineWidth', 1.1);
    end

    plot(truck1D(idx,1), truck1D(idx,2), '-', 'Color', c1, 'LineWidth', lw);
    plot(truck1D(idx,7), truck1D(idx,8), '--', 'Color', c1, 'LineWidth', 1.0);
    plot(truck1D(idx(end),1), truck1D(idx(end),2), 'o', ...
        'Color', c1, 'MarkerFaceColor', c1, 'MarkerSize', 3);
    plot(truck2D(idx,1), truck2D(idx,2), '-', 'Color', c2, 'LineWidth', lw);
    plot(truck2D(idx,7), truck2D(idx,8), '--', 'Color', c2, 'LineWidth', 1.0);
    plot(truck2D(idx(end),1), truck2D(idx(end),2), 'o', ...
        'Color', c2, 'MarkerFaceColor', c2, 'MarkerSize', 3);
    plot(truck3D(idx,1), truck3D(idx,2), '-', 'Color', c3, 'LineWidth', lw);
    plot(truck3D(idx,7), truck3D(idx,8), '--', 'Color', c3, 'LineWidth', 1.0);
    plot(truck3D(idx(end),1), truck3D(idx(end),2), 'o', ...
        'Color', c3, 'MarkerFaceColor', c3, 'MarkerSize', 3);

    axis equal;
    axis(xyRange);
    % 数字仅显示在最左列和最下行；10 m 刻度线在所有子图保留。
    tickAxes5 = gca;
    tickValuesY5 = unique([-50:10:50, -25, 25]);
    tickLabelsX5 = repmat({''}, size(-50:10:50));
    tickLabelsY5 = repmat({''}, size(tickValuesY5));
    if k == 4
        tickValuesX5 = -50:10:50;
        for tickIndex5 = 1:numel(tickValuesX5)
            if ismember(tickValuesX5(tickIndex5), -40:20:40)
                tickLabelsX5{tickIndex5} = num2str(tickValuesX5(tickIndex5));
            end
        end
    end
    if mod(tickAxes5.Layout.Tile-1, 3) == 0
        for tickIndex5 = 1:numel(tickValuesY5)
            if ismember(tickValuesY5(tickIndex5), -50:25:50)
                tickLabelsY5{tickIndex5} = num2str(tickValuesY5(tickIndex5));
            end
        end
    end
    set(tickAxes5, 'XTick', -50:10:50, 'YTick', tickValuesY5, ...
        'XTickLabel', tickLabelsX5, 'YTickLabel', tickLabelsY5);
    if k == 4
        xlabel('X [m]');
    end
    grid off;
    box on;


    if k == 1
        title({'Dual-region based Artificial', 'Potential Field Method'}, 'FontSize', 10);
    end
end

% 第 3 列 · 带速度信息的双区域避障
for k = 1:4
    nexttile(3*(k-1)+3);
    hold on;
    idx = find(tV <= times(k));
    for obs = 1:size(obstacleCenters, 1)
        x = obstacleCenters(obs,1) + obstacleDisplayRadius5*cos(alpha);
        y = obstacleCenters(obs,2) + obstacleDisplayRadius5*sin(alpha);
        fill(x, y, obsColor, 'EdgeColor', obsEdgeColor, 'LineWidth', 1.1);
    end

    plot(truck1V(idx,1), truck1V(idx,2), '-', 'Color', c1, 'LineWidth', lw);
    plot(truck1V(idx,7), truck1V(idx,8), '--', 'Color', c1, 'LineWidth', 1.0);
    plot(truck1V(idx(end),1), truck1V(idx(end),2), 'o', ...
        'Color', c1, 'MarkerFaceColor', c1, 'MarkerSize', 3);
    plot(truck2V(idx,1), truck2V(idx,2), '-', 'Color', c2, 'LineWidth', lw);
    plot(truck2V(idx,7), truck2V(idx,8), '--', 'Color', c2, 'LineWidth', 1.0);
    plot(truck2V(idx(end),1), truck2V(idx(end),2), 'o', ...
        'Color', c2, 'MarkerFaceColor', c2, 'MarkerSize', 3);
    plot(truck3V(idx,1), truck3V(idx,2), '-', 'Color', c3, 'LineWidth', lw);
    plot(truck3V(idx,7), truck3V(idx,8), '--', 'Color', c3, 'LineWidth', 1.0);
    plot(truck3V(idx(end),1), truck3V(idx(end),2), 'o', ...
        'Color', c3, 'MarkerFaceColor', c3, 'MarkerSize', 3);

    axis equal;
    axis(xyRange);
    % 数字仅显示在最左列和最下行；10 m 刻度线在所有子图保留。
    tickAxes5 = gca;
    tickValuesY5 = unique([-50:10:50, -25, 25]);
    tickLabelsX5 = repmat({''}, size(-50:10:50));
    tickLabelsY5 = repmat({''}, size(tickValuesY5));
    if k == 4
        tickValuesX5 = -50:10:50;
        for tickIndex5 = 1:numel(tickValuesX5)
            if ismember(tickValuesX5(tickIndex5), -40:20:40)
                tickLabelsX5{tickIndex5} = num2str(tickValuesX5(tickIndex5));
            end
        end
    end
    if mod(tickAxes5.Layout.Tile-1, 3) == 0
        for tickIndex5 = 1:numel(tickValuesY5)
            if ismember(tickValuesY5(tickIndex5), -50:25:50)
                tickLabelsY5{tickIndex5} = num2str(tickValuesY5(tickIndex5));
            end
        end
    end
    set(tickAxes5, 'XTick', -50:10:50, 'YTick', tickValuesY5, ...
        'XTickLabel', tickLabelsX5, 'YTickLabel', tickLabelsY5);
    if k == 4
        xlabel('X [m]');
    end
    grid off;
    box on;


    if k == 1
        title({'The Proposed Method', ' '}, 'FontSize', 10);
    end
end



% axis equal 会在宽图块两侧留白。收紧画布宽度，使子图充分利用版面，
% 并按实际绘图区校准横纵间距，保持圆形比例和当前字号。
for spacingIteration5 = 1:8
    drawnow;
    axes5 = findall(ancestor(tl5, 'figure'), 'Type', 'axes');
    plotBoxes5 = zeros(12, 4);
    for axesIndex5 = 1:numel(axes5)
        ax5 = axes5(axesIndex5);
        box5 = getpixelposition(ax5, true);
        ratio5 = ax5.PlotBoxAspectRatio(1)/ax5.PlotBoxAspectRatio(2);
        if box5(3)/box5(4) > ratio5
            width5 = box5(4)*ratio5;
            box5(1) = box5(1)+(box5(3)-width5)/2;
            box5(3) = width5;
        else
            height5 = box5(3)/ratio5;
            box5(2) = box5(2)+(box5(4)-height5)/2;
            box5(4) = height5;
        end
        plotBoxes5(ax5.Layout.Tile,:) = box5;
    end
    horizontalGaps5 = zeros(4, 2);
    verticalGaps5 = zeros(3, 3);
    for row5 = 1:4
        for column5 = 1:3
            tile5 = 3*(row5-1)+column5;
            if column5 < 3
                horizontalGaps5(row5,column5) = plotBoxes5(tile5+1,1) ...
                    - sum(plotBoxes5(tile5,[1 3]));
            end
            if row5 < 4
                verticalGaps5(row5,column5) = plotBoxes5(tile5,2) ...
                    - sum(plotBoxes5(tile5+3,[2 4]));
            end
        end
    end
    gapDifference5 = median(horizontalGaps5(:))-median(verticalGaps5(:));
    if abs(gapDifference5) < 1
        break;
    end
    position5 = get(ancestor(tl5, 'figure'), 'Position');
    position5(3) = position5(3)-3*gapDifference5;
    set(ancestor(tl5, 'figure'), 'Position', position5);
end

%% 导出图片
% 只想看图时可以跳过本节。
outputFolder = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
drawnow;

exportgraphics(fig1, fullfile(outputFolder, '01_distance_comparison.png'), 'Resolution', 220);
exportgraphics(fig1, fullfile(outputFolder, '01_distance_comparison.eps'), 'ContentType', 'vector');
exportgraphics(tl2, fullfile(outputFolder, '02_vehicle_states.png'), 'Resolution', 220);
exportgraphics(tl2, fullfile(outputFolder, '02_vehicle_states.eps'), 'ContentType', 'vector');
exportgraphics(fig4, fullfile(outputFolder, '03_avoidance_norm_comparison.png'), 'Resolution', 220);
exportgraphics(fig4, fullfile(outputFolder, '03_avoidance_norm_comparison.eps'), 'ContentType', 'vector');
exportgraphics(tl3, fullfile(outputFolder, '04_velocity_avoidance_components.png'), 'Resolution', 220);
exportgraphics(tl3, fullfile(outputFolder, '04_velocity_avoidance_components.eps'), 'ContentType', 'vector');
exportgraphics(tl5, fullfile(outputFolder, '05_trajectory_snapshots.png'), 'Resolution', 220);
exportgraphics(tl5, fullfile(outputFolder, '05_trajectory_snapshots.eps'), 'ContentType', 'vector');

%% 数据计算
% 距离与范数所用的模型信号。各张图的样式均可在上面的分节里直接改。
function xy = circleXY(log, truck, time)
center = loggedValues(log, 'center', truck, time);
xy = center(:,1:2);
end

function d = obstacleDistance(center, obstacles)
dx = center(:,1) - obstacles(:,1).';
dy = center(:,2) - obstacles(:,2).';
d = min(hypot(dx, dy), [], 2);
end

function [eia, partsNorm] = dualAvoidanceNorms(log, time)
eia = zeros(numel(time), 3);
if nargout > 1
    partsNorm = zeros(numel(time), 3, 3);
end
for truck = 1:3
    parts = avoidanceParts(log, truck, time);
    eia(:,truck) = vecnorm(sum(parts, 3), 2, 2);
    if nargout > 1
        partsNorm(:,:,truck) = squeeze(vecnorm(parts, 2, 2));
    end
end
end

function parts = avoidanceParts(log, truck, time)
% 对同一个避障对象先合成向量，再取范数。
parts(:,:,1) = loggedValues(log, 'tractorPair1a', truck, time) + ...
    loggedValues(log, 'tractorPair1b', truck, time) + ...
    loggedValues(log, 'trailerPair1a', truck, time) + ...
    loggedValues(log, 'trailerPair1b', truck, time);
parts(:,:,2) = loggedValues(log, 'tractorPair2a', truck, time) + ...
    loggedValues(log, 'tractorPair2b', truck, time) + ...
    loggedValues(log, 'trailerPair2a', truck, time) + ...
    loggedValues(log, 'trailerPair2b', truck, time);
parts(:,:,3) = loggedValues(log, 'tractorObs', truck, time) + ...
    loggedValues(log, 'trailerObs', truck, time);
end

function values = loggedValues(log, prefix, truck, time)
name = sprintf('%s%d', prefix, truck);
signal = log.get(name);
series = signal.Values;
assert(isequal(series.Time(:), time(:)), '信号 %s 的采样时刻与仿真时间不一致。', name);
if series.IsTimeFirst
    values = reshape(series.Data, numel(time), []);
else
    values = reshape(series.Data, [], numel(time)).';
end
end
