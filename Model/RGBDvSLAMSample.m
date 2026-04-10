%% [3D 포인트 클라우드 매핑 - Pose Graph SLAM + Loop Closure]
clear; clc; close all;

%% 1. 데이터 경로 설정
dataFolder = 'C:/Users/JungiHong/Downloads/rgbd_dataset_freiburg1_room'; 
imdsColor = imageDatastore(fullfile(dataFolder, 'rgb'));
imdsDepth = imageDatastore(fullfile(dataFolder, 'depth'));

%% 2. 카메라 파라미터 (TUM 데이터셋 고정값)
fx = 517.3; fy = 516.5; cx = 318.6; cy = 255.3;
[X_grid, Y_grid] = meshgrid(1:640, 1:480);

%% 3. 키프레임 포인트 클라우드 생성
nFrames = min(numel(imdsColor.Files), numel(imdsDepth.Files));
frameIdx = 1:5:nFrames;
numKF = numel(frameIdx);
keyframes = cell(numKF, 1);

fprintf('[1/4] 키프레임 포인트 클라우드 생성 중... (%d장)\n', numKF);
for k = 1:numKF
    i = frameIdx(k);
    I_rgb = readimage(imdsColor, i);
    I_depth = readimage(imdsDepth, i);
    
    Z = double(I_depth) / 5000;
    valid = Z > 0.2 & Z < 3.0;
    
    X = (X_grid(valid) - cx) .* Z(valid) / fx;
    Y = (Y_grid(valid) - cy) .* Z(valid) / fy;
    
    Rc = I_rgb(:,:,1); Gc = I_rgb(:,:,2); Bc = I_rgb(:,:,3);
    colors = [Rc(valid), Gc(valid), Bc(valid)];
    
    ptCloud = pointCloud([X, Y, Z(valid)], 'Color', colors);
    keyframes{k} = pcdownsample(ptCloud, 'gridAverage', 0.05);
end
fprintf('  완료.\n');

%% 4. Pose Graph 구축
pg = poseGraph3D;

% --- 4-1. 오도메트리 엣지 (연속 프레임 간 ICP) ---
fprintf('[2/4] 오도메트리 계산 중...\n');
odomPositions = zeros(numKF, 3);
accumPose = eye(4);

for k = 2:numKF
    tform = pcregistericp(keyframes{k}, keyframes{k-1}, ...
        'Metric', 'pointToPlane', 'MaxIterations', 50);
    
    relPose = tform2posevec(tform.A);
    addRelativePose(pg, relPose);
    
    accumPose = accumPose * tform.A;
    odomPositions(k,:) = accumPose(1:3, 4)';
    
    if mod(k, 30) == 0
        fprintf('  %d/%d\n', k, numKF);
    end
end
fprintf('  완료.\n');

% --- 4-2. 루프 클로저 감지 ---
fprintf('[3/4] 루프 클로저 감지 중...\n');
loopCount = 0;
loopCheckInterval = 5;
loopCandidateStep = 10;
loopRMSEThreshold = 0.015;
minTemporalGap = 15;
spatialThreshold = 1.0;
defaultInfo = [1 0 0 0 0 0 1 0 0 0 0 1 0 0 0 1 0 0 1 0 1];

for k = minTemporalGap+1 : loopCheckInterval : numKF
    candidates = 1:loopCandidateStep:k-minTemporalGap;
    for j = candidates
        if norm(odomPositions(k,:) - odomPositions(j,:)) > spatialThreshold
            continue;
        end
        
        [tformLoop, ~, rmseLoop] = pcregistericp(keyframes{k}, keyframes{j}, ...
            'Metric', 'pointToPlane', 'MaxIterations', 50);
        
        if rmseLoop < loopRMSEThreshold
            relPose = tform2posevec(tformLoop.A);
            infoVec = defaultInfo * (1/rmseLoop);
            addRelativePose(pg, relPose, infoVec, [k, j]);
            loopCount = loopCount + 1;
        end
    end
end
fprintf('  루프 클로저 %d개 감지.\n', loopCount);

%% 5. 포즈 그래프 최적화
pgOpt = optimizePoseGraph(pg);
fprintf('[4/4] 포즈 그래프 최적화 완료.\n');

%% 6. 최적화된 포즈로 3D 지도 재구성
player = pcplayer([-2 2], [-2 2], [0 4], 'VerticalAxis', 'y', 'VerticalAxisDir', 'down');
title(player.Axes, '최적화된 3D 지도');

globalMap = pointCloud(zeros(0,3));
poses = nodeEstimates(pgOpt);

for k = 1:numKF
    t = poses(k, 1:3);
    q = poses(k, 4:7);
    R_mat = quat2rotm_local(q);
    
    tf = rigidtform3d(R_mat, t);
    ptCloudWorld = pctransform(keyframes{k}, tf);
    globalMap = pcmerge(globalMap, ptCloudWorld, 0.03);
    view(player, globalMap);
end

disp('최적화된 3D 지도 생성이 완료되었습니다!');

%% === 로컬 함수 ===
function posevec = tform2posevec(T)
    t = T(1:3, 4)';
    R = T(1:3, 1:3);
    q = rotm2quat_local(R);
    posevec = [t, q];
end

function q = rotm2quat_local(R)
    tr = trace(R);
    if tr > 0
        s = 0.5 / sqrt(tr + 1);
        w = 0.25 / s;
        x = (R(3,2) - R(2,3)) * s;
        y = (R(1,3) - R(3,1)) * s;
        z = (R(2,1) - R(1,2)) * s;
    elseif R(1,1) > R(2,2) && R(1,1) > R(3,3)
        s = 2 * sqrt(1 + R(1,1) - R(2,2) - R(3,3));
        w = (R(3,2) - R(2,3)) / s;
        x = 0.25 * s;
        y = (R(1,2) + R(2,1)) / s;
        z = (R(1,3) + R(3,1)) / s;
    elseif R(2,2) > R(3,3)
        s = 2 * sqrt(1 + R(2,2) - R(1,1) - R(3,3));
        w = (R(1,3) - R(3,1)) / s;
        x = (R(1,2) + R(2,1)) / s;
        y = 0.25 * s;
        z = (R(2,3) + R(3,2)) / s;
    else
        s = 2 * sqrt(1 + R(3,3) - R(1,1) - R(2,2));
        w = (R(2,1) - R(1,2)) / s;
        x = (R(1,3) + R(3,1)) / s;
        y = (R(2,3) + R(3,2)) / s;
        z = 0.25 * s;
    end
    q = [w x y z];
end

function R = quat2rotm_local(q)
    w = q(1); x = q(2); y = q(3); z = q(4);
    R = [1-2*(y^2+z^2),  2*(x*y-w*z),    2*(x*z+w*y);
         2*(x*y+w*z),    1-2*(x^2+z^2),  2*(y*z-w*x);
         2*(x*z-w*y),    2*(y*z+w*x),    1-2*(x^2+y^2)];
end