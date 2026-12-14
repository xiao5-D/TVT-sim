function fig = plot_truck_trajectories(out_apf_single, out_apf_dual, out_velocity, obstacleCenters, obstacleRadius)
% 完整静态轨迹：run_truck_sim_all 仿真结束后自动调用。
% 在三个方法对应的小节中直接修改 plot、标题和线型即可。

truck1S = out_apf_single.truck1_APF;
truck2S = out_apf_single.truck2_APF;
truck3S = out_apf_single.truck3_APF;
truck1D = out_apf_dual.truck1_apf_dual;
truck2D = out_apf_dual.truck2_apf_dual;
truck3D = out_apf_dual.truck3_apf_dual;
truck1V = out_velocity.truck1;
truck2V = out_velocity.truck2;
truck3V = out_velocity.truck3;
refS = [out_apf_single.p1d; out_apf_single.p2d; out_apf_single.p3d];
refD = [out_apf_dual.p1d_apf_dual; out_apf_dual.p2d_apf_dual; out_apf_dual.p3d_apf_dual];
refV = [out_velocity.p1d; out_velocity.p2d; out_velocity.p3d];

% 三种方法共用坐标范围，包含完整车头、挂车轨迹及参考轨迹。
states = [truck1S; truck2S; truck3S; truck1D; truck2D; truck3D; truck1V; truck2V; truck3V];
references = [refS; refD; refV];
xExtent = [states(:,1); states(:,7); references(:,1); ...
    obstacleCenters(:,1)-obstacleRadius; obstacleCenters(:,1)+obstacleRadius];
yExtent = [states(:,2); states(:,8); references(:,2); ...
    obstacleCenters(:,2)-obstacleRadius; obstacleCenters(:,2)+obstacleRadius];
xyRange = [floor(min(xExtent)-2), ceil(max(xExtent)+2), ...
    floor(min(yExtent)-2), ceil(max(yExtent)+2)];

c1 = [0.00, 0.45, 0.74];
c2 = [0.85, 0.33, 0.10];
c3 = [0.93, 0.69, 0.13];
lw = 1.5;
obsColor = [0.34, 0.37, 0.44];
refColor = [0.65, 0.65, 0.65];
alpha = linspace(0, 2*pi, 81);

fig = figure(6);
clf(fig);
set(fig, 'Name', 'Three-method static trajectories', 'NumberTitle', 'off', ...
    'Color', 'w', 'Position', [40 80 1380 540], 'Visible', 'on');
layout = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
axesHandles = gobjects(1, 3);
h = gobjects(1, 3);

%% 单区域 APF
axesHandles(1) = nexttile(layout, 1);
hold on;
for obs = 1:size(obstacleCenters, 1)
    obstacleHandle = fill(obstacleCenters(obs,1)+obstacleRadius*cos(alpha), ...
        obstacleCenters(obs,2)+obstacleRadius*sin(alpha), obsColor, 'EdgeColor', 'none');
end
% 灰色点线为参考路径，彩色实线和虚线分别为车头与挂车轨迹。
referenceHandle = plot(out_apf_single.p1d(:,1), out_apf_single.p1d(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(out_apf_single.p2d(:,1), out_apf_single.p2d(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(out_apf_single.p3d(:,1), out_apf_single.p3d(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
h(1) = plot(truck1S(:,1), truck1S(:,2), '-', 'Color', c1, 'LineWidth', lw);
plot(truck1S(:,7), truck1S(:,8), '--', 'Color', c1, 'LineWidth', 0.9);
h(2) = plot(truck2S(:,1), truck2S(:,2), '-', 'Color', c2, 'LineWidth', lw);
plot(truck2S(:,7), truck2S(:,8), '--', 'Color', c2, 'LineWidth', 0.9);
h(3) = plot(truck3S(:,1), truck3S(:,2), '-', 'Color', c3, 'LineWidth', lw);
plot(truck3S(:,7), truck3S(:,8), '--', 'Color', c3, 'LineWidth', 0.9);
title('Traditional Artificial Potential Field Method', 'FontSize', 10, 'FontWeight', 'normal');
xlabel('X [m]'); ylabel('Y [m]');
axis equal; axis(xyRange); grid off; box on;
trailerHandle = plot(NaN, NaN, 'k--', 'LineWidth', 0.9);
lg = legend([h, trailerHandle, referenceHandle, obstacleHandle], ...
    {'Vehicle 1 tractor', 'Vehicle 2 tractor', 'Vehicle 3 tractor', 'Trailer', 'Reference', 'Obstacle'}, ...
    'NumColumns', 6, 'FontSize', 9, 'Box', 'off');
lg.Layout.Tile = 'north';

%% 双区域 APF
axesHandles(2) = nexttile(layout, 2);
hold on;
for obs = 1:size(obstacleCenters, 1)
    fill(obstacleCenters(obs,1)+obstacleRadius*cos(alpha), ...
        obstacleCenters(obs,2)+obstacleRadius*sin(alpha), obsColor, 'EdgeColor', 'none');
end
plot(out_apf_dual.p1d_apf_dual(:,1), out_apf_dual.p1d_apf_dual(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(out_apf_dual.p2d_apf_dual(:,1), out_apf_dual.p2d_apf_dual(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(out_apf_dual.p3d_apf_dual(:,1), out_apf_dual.p3d_apf_dual(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(truck1D(:,1), truck1D(:,2), '-', 'Color', c1, 'LineWidth', lw);
plot(truck1D(:,7), truck1D(:,8), '--', 'Color', c1, 'LineWidth', 0.9);
plot(truck2D(:,1), truck2D(:,2), '-', 'Color', c2, 'LineWidth', lw);
plot(truck2D(:,7), truck2D(:,8), '--', 'Color', c2, 'LineWidth', 0.9);
plot(truck3D(:,1), truck3D(:,2), '-', 'Color', c3, 'LineWidth', lw);
plot(truck3D(:,7), truck3D(:,8), '--', 'Color', c3, 'LineWidth', 0.9);
title('Dual-region based Artificial Potential Field Method', 'FontSize', 10, 'FontWeight', 'normal');
xlabel('X [m]'); ylabel('Y [m]');
axis equal; axis(xyRange); grid off; box on;

%% 带速度信息的方法
axesHandles(3) = nexttile(layout, 3);
hold on;
for obs = 1:size(obstacleCenters, 1)
    fill(obstacleCenters(obs,1)+obstacleRadius*cos(alpha), ...
        obstacleCenters(obs,2)+obstacleRadius*sin(alpha), obsColor, 'EdgeColor', 'none');
end
plot(out_velocity.p1d(:,1), out_velocity.p1d(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(out_velocity.p2d(:,1), out_velocity.p2d(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(out_velocity.p3d(:,1), out_velocity.p3d(:,2), ':', 'Color', refColor, 'LineWidth', 0.9);
plot(truck1V(:,1), truck1V(:,2), '-', 'Color', c1, 'LineWidth', lw);
plot(truck1V(:,7), truck1V(:,8), '--', 'Color', c1, 'LineWidth', 0.9);
plot(truck2V(:,1), truck2V(:,2), '-', 'Color', c2, 'LineWidth', lw);
plot(truck2V(:,7), truck2V(:,8), '--', 'Color', c2, 'LineWidth', 0.9);
plot(truck3V(:,1), truck3V(:,2), '-', 'Color', c3, 'LineWidth', lw);
plot(truck3V(:,7), truck3V(:,8), '--', 'Color', c3, 'LineWidth', 0.9);
title('The Proposed Method', 'FontSize', 10, 'FontWeight', 'normal');
xlabel('X [m]'); ylabel('Y [m]');
axis equal; axis(xyRange); grid off; box on;

set(axesHandles, 'FontSize', 10);
linkaxes(axesHandles, 'xy');
drawnow;
end
