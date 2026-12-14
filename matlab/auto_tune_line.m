%% auto_tune_line.m
% 与 STM32 当前正式 main.c 配套的循迹 PD 自动搜索脚本。
%
% 固件发送：error,steer,base,left_cmd,right_cmd\r\n
% 固件接收：KP=xxx、KI=xxx、KD=xxx（数值是 Q8 原始值）
% 实际增益：Kp=KP/256，Ki=KI/256，Kd=KD/256。
%
% 注意：这不是 pidtune。循迹传感器的误差是离散量，车辆和赛道又是
% 非线性系统，因此这里采用“实车网格搜索”：逐组发送参数，采集误差，
% 用误差绝对值和误差变化率计算评分，评分最低者作为候选参数。

clear; clc;

%% 1. 串口配置
port = "COM12";       % 改成设备管理器中 USB-TTL 的 COM 号
baud = 115200;       % 当前 bluetooth.c 的 USART3 配置是 115200 8N1

% 当前工程的遥测周期约为 20 ms；每组测试 1 秒，约 50 个样本。
% 相比原来的 8 秒，每组测试时间缩短约三分之二。
testSeconds = 1;
settleSeconds = 0.5; % 换参数后等待控制器稳定，不计入评分

% 先只搜索 KP、KD，KI 固定为 0，避免积分导致丢线后继续累积。
% 5 个 KP × 3 个 KD = 15 组测试。
kpList = [100 140 180 220 260];
kdList = [40 80 120];
ki = 0;

% 串口不能同时被 VOFA+、串口助手和 MATLAB 打开。
s = serialport(port, baud, "Timeout", 0.25);
configureTerminator(s, "LF");
cleanup = onCleanup(@() clearSerial(s));
flush(s);

fprintf("开始自动搜索，共 %d 组参数。\n", numel(kpList) * numel(kdList));
fprintf("请确认小车在连续黑线上运行，并准备随时断电。\n\n");

result = zeros(numel(kpList) * numel(kdList), 7);
row = 0;

%% 2. 逐组发送参数并采集遥测
for kp = kpList
    for kd = kdList
        row = row + 1;

        % 发送当前组 Q8 参数。固件收到换行后立即生效。
        writeline(s, sprintf("KP=%d", kp));
        writeline(s, sprintf("KI=%d", ki));
        writeline(s, sprintf("KD=%d", kd));
        pause(settleSeconds);
        flush(s);

        errors = [];
        bases = [];
        steers = [];
        leftCmds = [];
        rightCmds = [];
        rxBuffer = uint8([]);  % 保留尚未接收完整的半行数据

        t0 = tic;
        while toc(t0) < testSeconds
            available = s.NumBytesAvailable;
            if available == 0
                pause(0.001);
                continue;
            end

            % 一次性读取当前缓冲区的全部字节，而不是每次 readline() 等一行。
            % 这样 MATLAB 只需少量串口调用，适合连续 FireWater 遥测。
            % 不同 MATLAB 版本的 read() 可能返回行向量或列向量；
            % 统一转成列向量，避免 vertcat 维度不一致。
            rxBytes = read(s, available, "uint8");
            rxBuffer = [rxBuffer; rxBytes(:)]; %#ok<AGROW>
            lf = find(rxBuffer == uint8(10), 1, "last");
            if isempty(lf)
                continue;  % 当前只有半行，留到下一批字节再拼接
            end

            completeBytes = rxBuffer(1:lf);
            rxBuffer = rxBuffer(lf + 1:end);
            lines = splitlines(string(char(completeBytes.')));

            % 一批字节可能包含多行，全部解析，避免丢弃已到达的数据。
            for n = 1:numel(lines)
                values = sscanf(strtrim(lines(n)), "%f,%f,%f,%f,%f");
                if numel(values) == 5
                    errors(end+1) = values(1); %#ok<SAGROW>
                    steers(end+1) = values(2); %#ok<SAGROW>
                    bases(end+1) = values(3); %#ok<SAGROW>
                    leftCmds(end+1) = values(4); %#ok<SAGROW>
                    rightCmds(end+1) = values(5); %#ok<SAGROW>
                end
            end
        end

        % base=0 表示等待、终点或丢线停车；这些样本不能当作正常响应。
        valid = bases > 0;
        validCount = nnz(valid);

        if validCount < 20
            cost = Inf;
            meanAbsError = Inf;
            meanDeltaError = Inf;
        else
            e = errors(valid);
            meanAbsError = mean(abs(e));
            meanDeltaError = mean(abs(diff(e)));

            % 第一项要求贴线，第二项抑制左右摆动。
            cost = meanAbsError + 0.25 * meanDeltaError;
        end

        result(row,:) = [kp, ki, kd, cost, meanAbsError, ...
                         meanDeltaError, validCount];

        fprintf("[%2d/%2d] KP=%3d KD=%3d  有效=%3d  误差=%.2f  评分=%.2f\n", ...
            row, size(result,1), kp, kd, validCount, meanAbsError, cost);
    end
end

%% 3. 输出并发送最佳参数
validRows = isfinite(result(:,4));
if ~any(validRows)
    error(["没有得到有效测试数据。请先确认遥测中的 base、left_cmd、", ...
           "right_cmd 不再全部为 0，并检查循迹传感器是否压在黑线上。"]);
end

validResult = result(validRows,:);
[~, bestIndex] = min(validResult(:,4));
best = validResult(bestIndex,:);

fprintf("\n候选最佳 Q8 参数：KP=%d，KI=%d，KD=%d\n", ...
    best(1), best(2), best(3));
fprintf("实际参数：Kp=%.5f，Ki=%.5f，Kd=%.5f\n", ...
    best(1)/256, best(2)/256, best(3)/256);

writeline(s, sprintf("KP=%d", round(best(1))));
writeline(s, sprintf("KI=%d", round(best(2))));
writeline(s, sprintf("KD=%d", round(best(3))));

% 保存结果，便于后续画图和比较不同赛道测试。
if ~exist("results", "dir")
    mkdir("results");
end
timestamp = datestr(now, "yyyymmdd_HHMMSS");
resultFile = fullfile("results", "pid_search_" + timestamp + ".csv");
writematrix(result, resultFile);
fprintf("完整搜索结果已保存到：%s\n", resultFile);

%% 4. 画出各组评分
figure("Name", "循迹 PID 自动搜索");
scatter3(validResult(:,1), validResult(:,3), validResult(:,4), 70, validResult(:,4), "filled");
xlabel("KP_Q8"); ylabel("KD_Q8"); zlabel("评分（越低越好）");
title("实车循迹 PD 网格搜索"); grid on; colorbar;

function clearSerial(s)
    if isvalid(s)
        clear s;
    end
end
