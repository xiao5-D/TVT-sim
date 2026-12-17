clear; 
clc; 
close all;

% 依次运行同目录下的三种避障仿真，保留各原脚本的参数和输出命名。
modelFolder = fileparts(mfilename('fullpath'));

%% 共用车辆、参考轨迹和障碍物参数
common = struct();
common.time = 100;
common.L1 = 3;
common.L2 = 3.3; % 挂车车轴到铰接点的距离，区别于车厢长度
common.Lh = 1;
common.fan = 60;
common.feed = 0;

% 车身尺寸（m）：牵引车 4.2×2.4，挂车车厢 2.0×2.2。
% 牵引车轮廓以轴间中点对称，挂车车厢以挂车车轴为中心。
common.body.tractorLength = 4.2;
common.body.tractorWidth = 2.4;
common.body.trailerLength = 2.0;
common.body.trailerWidth = 2.4;

common.Ampl = 40;
common.A1 = 3;
common.B1 = -1;
common.A2 = 3;
common.B2 = 0;
common.A3 = -2;
common.B3 = 0;
common.q1_initial = [0, 40, 0, 0];
common.q2_initial = [-32, -21, pi/2, 0];
common.q3_initial = [34, -19, -pi/2, 0];
% 沿用原航向和零初始铰接角，按新 L2 计算挂车车轴位置。
for truck = 1:3
    pose = common.(sprintf('q%d_initial', truck));
    direction = [cos(pose(3)), sin(pose(3))];
    trailerAxle = pose(1:2) + (common.Lh-common.L2)*direction;
    common.(sprintf('q%d_initial_off', truck)) = [trailerAxle, pose(3), 0];
end

obstacleCenters = [
      0,   0
      1,  29
    0.2, -27
    -21,  13
     18, -13
     22,  11
    -20,  -8
    -32,   2
     32,  -7
    -27, -40
     33,  27
    -17,  32
     14, -29
];
obstacleRadius = 1;
safetyMargin = 0.5;

% 本车铰接约束对应的前后轴间距也随 L2 更新。
common.r_30 = sqrt(common.L2^2 + common.Lh^2 - 2*common.L2*common.Lh*cos(pi/6));
common.r_60 = sqrt(common.L2^2 + common.Lh^2 - 2*common.L2*common.Lh*cos(pi/3));
common.filphi = 0.01;
common.sat = inf;
common.fil = 0;
common.ratelim = 100;
common.limv1 = 300;
common.limv2 = 300;

% 两种双区域方法统一使用牵引车前后轴中点、挂车车轴中心。
% 模型的“避障中心”子系统同时计算这两个位置及其对应速度。
twoCircles = common;
twoCircles.tractorRadius = 2.42;
twoCircles.trailerRadius = 1.68;
twoCircles.obstacleStates = [obstacleCenters, zeros(size(obstacleCenters))];
twoCircles.r = twoCircles.tractorRadius + obstacleRadius + safetyMargin;
twoCircles.r_off = twoCircles.trailerRadius + obstacleRadius + safetyMargin;
twoCircles.rm_on_on = 2 * twoCircles.tractorRadius + safetyMargin;
twoCircles.rm_on_off = twoCircles.tractorRadius + twoCircles.trailerRadius + safetyMargin;
twoCircles.rm_off_off = 2 * twoCircles.trailerRadius + safetyMargin;
twoCircles.ka11 = 1;
twoCircles.ka12 = 1;

%% 带速度信息的双区域避障
velocity = twoCircles;
velocity.R = 40;
velocity.style = -1;
velocity.ka = 0.008;
velocity.kav = 0.8;
velocity.ka_self = 0.001;
velocity.thetalim = inf;
velocity.philim = pi/2;

out_velocity = runModel(modelFolder, 'truck_simulink', velocity);
exportOutputs(out_velocity, '');

%% 单区域 APF
singleAPF = common;
singleAPF.q2_initial = [-33, -22, pi/2, 0];
pose = singleAPF.q2_initial;
trailerAxle = pose(1:2) + (common.Lh-common.L2)*[cos(pose(3)), sin(pose(3))];
singleAPF.q2_initial_off = [trailerAxle, pose(3), 0];
singleAPF.obstacleCenters = obstacleCenters;
singleAPF.R = 40;
singleAPF.ka = 0.019;
singleAPF.ka_self = 1e-6;
singleAPF.apfTrailerCenterOffset = (common.L1 + common.L2 - common.Lh) / 2;
singleAPF.apfVehicleRadius = 3.5;
singleAPF.apfObstacleRadius = obstacleRadius;
singleAPF.apfSafetyMargin = safetyMargin;
singleAPF.apfSoftening = 0;
singleAPF.apfWeightExponent = 3.8;
singleAPF.thetalim = 1.3;
singleAPF.philim = 2.5;
validateattributes(singleAPF.apfTrailerCenterOffset, {'numeric'}, ...
    {'scalar', 'real', 'finite', 'nonnegative', '<=', common.L2});

out_apf_single = runModel(modelFolder, 'truck_simulink_APF_single', singleAPF);
% 沿用原脚本的距离定义，取牵引车后轴到最近障碍物圆心的距离。
for truck = 1:3
    state = out_apf_single.get(sprintf('truck%d_APF', truck));
    dx = state(:,1) - obstacleCenters(:,1).';
    dy = state(:,2) - obstacleCenters(:,2).';
    out_apf_single.(sprintf('dis%d_APF', truck)) = min(hypot(dx, dy), [], 2);
end
exportOutputs(out_apf_single, '_single');

%% 双区域 APF
dualAPF = twoCircles;
dualAPF.R = 40;
dualAPF.style = 1;
dualAPF.ka = 0.05;
dualAPF.kav = 0;
dualAPF.ka_self = 1e-6;
dualAPF.thetalim = 1.3;
dualAPF.philim = 2.5;

out_apf_dual = runModel(modelFolder, 'truck_simulink_APF_dual', dualAPF);
exportOutputs(out_apf_dual, '');

%% 三组仿真结束后，自动显示并保存完整参考轨迹与实际轨迹
staticFigure = plot_truck_trajectories(out_apf_single, out_apf_dual, ...
    out_velocity, obstacleCenters, obstacleRadius);
figureFolder = fullfile(modelFolder, 'figures');
if ~isfolder(figureFolder)
    mkdir(figureFolder);
end
exportgraphics(staticFigure, fullfile(figureFolder, '06_static_trajectories.png'), 'Resolution', 220);

%% 本地函数
function result = runModel(folder, model, parameters)
modelFile = fullfile(folder, [model '.slx']);
if bdIsLoaded(model)
    loadedFile = get_param(model, 'FileName');
    expectedFile = char(java.io.File(modelFile).getCanonicalPath());
    if ~strcmpi(loadedFile, expectedFile)
        if strcmp(get_param(model, 'Dirty'), 'on')
            error('请先保存或关闭另一个目录下的同名模型：%s', loadedFile);
        end
        close_system(model, 0);
    end
end
load_system(modelFile);

fprintf('正在运行 %s（%g s）\n', model, parameters.time);
input = Simulink.SimulationInput(model);
names = fieldnames(parameters);
for index = 1:numel(names)
    name = names{index};
    input = input.setVariable(name, parameters.(name));
end
input = input.setModelParameter('ReturnWorkspaceOutputs', 'on', ...
    'SignalLogging', 'on', 'SignalLoggingName', 'comparisonSignals');
% 本次仿真停用只用于显示的 XY Graph。轨迹数据仍由 To Workspace 记录。
xyGraphs = find_system(model, 'LookUnderMasks', 'all', ...
    'ReferenceBlock', 'simulink/Sinks/XY Graph');
for index = 1:numel(xyGraphs)
    input = input.setBlockParameter(xyGraphs{index}, 'Commented', 'on');
end
restoreLogging = logComparisonSignals(model); %#ok<NASGU>
result = sim(input);
end

function restoreLogging = logComparisonSignals(model)
% 临时记录实际进入避障控制律的向量和避障圆心。
paths = {};
names = {};
for truck = 1:3
    controller = sprintf('%s/控制率%d', model, truck);
    switch model
        case 'truck_simulink_APF_single'
            paths = [paths, {[controller '/Single-region APF'], ...
                [controller '/Single-region APF/Vehicle circle 1']}]; %#ok<AGROW>
            names = [names, {sprintf('external%d', truck), ...
                sprintf('center%d', truck)}]; %#ok<AGROW>
        otherwise
            blocks = find_system(controller, 'SearchDepth', 1, ...
                'LookUnderMasks', 'all', 'BlockType', 'SubSystem');
            tractor = blocks{~cellfun('isempty', regexp(blocks, ...
                '/Tracking and Avoidance Vectors\s*$', 'once'))};
            trailer = blocks{~cellfun('isempty', regexp(blocks, ...
                '/Tracking and Avoidance Vectors\s*2$', 'once'))};
            % 两个子系统的 other1、other2 分别对应其余两辆车（按编号排列）。
            tractorBlocks = {'/车头和障碍物', '/在轴和在轴', ...
                '/离轴和在轴', '/在轴和在轴1', '/离轴和在轴1'};
            trailerBlocks = {'/Add', '/离轴和在轴', '/离轴和离轴', ...
                '/离轴和在轴1', '/离轴和离轴1'};
            paths = [paths, cellfun(@(block) [tractor block], tractorBlocks, 'UniformOutput', false), ...
                cellfun(@(block) [trailer block], trailerBlocks, 'UniformOutput', false)]; %#ok<AGROW>
            prefixes = {'tractorObs', 'tractorPair1a', 'tractorPair1b', ...
                'tractorPair2a', 'tractorPair2b', 'trailerObs', ...
                'trailerPair1a', 'trailerPair1b', 'trailerPair2a', 'trailerPair2b'};
            names = [names, strcat(prefixes, num2str(truck))]; %#ok<AGROW>
            paths{end+1} = sprintf('%s/避障中心%d', model, truck); %#ok<AGROW>
            names{end+1} = sprintf('center%d', truck); %#ok<AGROW>
    end
end

ports = zeros(numel(paths), 1);
previous = cell(numel(paths), 3);
for index = 1:numel(paths)
    handles = get_param(paths{index}, 'PortHandles');
    ports(index) = handles.Outport(1);
    previous(index,:) = {get_param(ports(index), 'DataLogging'), ...
        get_param(ports(index), 'DataLoggingNameMode'), ...
        get_param(ports(index), 'DataLoggingName')};
end
restoreLogging = onCleanup(@() resetSignalLogging(ports, previous));
for index = 1:numel(ports)
    set_param(ports(index), 'DataLogging', 'on', ...
        'DataLoggingNameMode', 'Custom', 'DataLoggingName', names{index});
end
end

function resetSignalLogging(ports, previous)
for index = 1:numel(ports)
    set_param(ports(index), 'DataLoggingName', previous{index,3}, ...
        'DataLoggingNameMode', previous{index,2}, 'DataLogging', previous{index,1});
end
end

function exportOutputs(result, suffix)
names = setdiff(who(result), {'comparisonSignals'}, 'stable');
for index = 1:numel(names)
    name = names{index};
    assignin('caller', [name suffix], result.get(name));
end
end

