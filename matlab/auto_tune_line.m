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

clear; clc;  % 清除旧变量和命令行输出。

%% 1. 串口配置
port = "COM12";       % 改成设备管理器中 USB-TTL 的 COM 号
baud = 115200;       % 当前 bluetooth.c 的 USART3 配置是 115200 8N1

% 当前工程的遥测周期约为 20 ms；每组测试 1 秒，约 50 个样本。
% 相比原来的 8 秒，每组测试时间缩短约三分之二。
testSeconds = 1;  % 每组只统计一秒。
settleSeconds = 0.5; % 换参数后等待控制器稳定，不计入评分

% 先只搜索 KP、KD，KI 固定为 0，避免积分导致丢线后继续累积。
% 5 个 KP × 3 个 KD = 15 组测试。
kpList = [100 140 180 220 260];  % 比例增益候选值，单位Q8。
kdList = [40 80 120];  % 微分增益候选值，单位Q8。
ki = 0;  % 关闭积分，让搜索只改变比例和微分。

% 串口不能同时被 VOFA+、串口助手和 MATLAB 打开。
s = serialport(port, baud, "Timeout", 0.25);  % 打开串口并设置读取超时。
configureTerminator(s, "LF");  % 约定每帧以换行结束。
cleanup = onCleanup(@() clearSerial(s));  % 创建清理回调，脚本结束后如仍占用串口可执行clear。
flush(s);  % 清空历史收发数据。

fprintf("开始自动搜索，共 %d 组参数。\n", numel(kpList) * numel(kdList));  % 显示候选组合数量。
fprintf("请确认小车在连续黑线上运行，并准备随时断电。\n\n");  % 提醒操作者准备断电。

result = zeros(numel(kpList) * numel(kdList), 7);  % 预分配结果矩阵，每种组合占一行。
row = 0;  % 从零开始计数。

%% 2. 逐组发送参数并采集遥测
for kp = kpList  % 依次选择比例系数。
    for kd = kdList  % 对每个比例系数遍历微分系数。
        row = row + 1;  % 切换到下一行结果。

        % 发送当前组 Q8 参数。固件收到换行后立即生效。
        writeline(s, sprintf("KP=%d", kp));  % 下发比例增益。
        writeline(s, sprintf("KI=%d", ki));  % 下发积分增益。
        writeline(s, sprintf("KD=%d", kd));  % 下发微分增益。
        pause(settleSeconds);  % 等待控制响应稳定。
        flush(s);  % 丢弃换参过渡期的样本。

        errors = [];  % 清空偏差序列。
        bases = [];  % 清空基础速度序列。
        steers = [];  % 清空转向序列。
        leftCmds = [];  % 清空左轮指令。
        rightCmds = [];  % 清空右轮指令。
        rxBuffer = uint8([]);  % 保留尚未接收完整的半行数据

        t0 = tic;  % 记下测试开始时刻。
        while toc(t0) < testSeconds  % 在本组时间内反复取数。
            available = s.NumBytesAvailable;  % 查询已经到达的字节数。
            if available == 0  % 暂时没有新数据时。
                pause(0.001);  % 短暂让出处理器。
                continue;  % 跳到下一轮检查。
            end

            % 一次性读取当前缓冲区的全部字节，而不是每次 readline() 等一行。
            % 这样 MATLAB 只需少量串口调用，适合连续 FireWater 遥测。
            % 不同 MATLAB 版本的 read() 可能返回行向量或列向量；
            % 统一转成列向量，避免 vertcat 维度不一致。
            rxBytes = read(s, available, "uint8");  % 一次读完当前可用字节。
            rxBuffer = [rxBuffer; rxBytes(:)]; %#ok<AGROW>  % 用冒号统一成列向量，避免拼接维度错误。
            lf = find(rxBuffer == uint8(10), 1, "last");  % 找最后一个换行，后面可能还有半帧。
            if isempty(lf)  % 检查是否缺少完整行。
                continue;  % 当前只有半行，留到下一批字节再拼接
            end

            completeBytes = rxBuffer(1:lf);  % 截取所有完整帧。
            rxBuffer = rxBuffer(lf + 1:end);  % 剩余字节留给下次解析。
            lines = splitlines(string(char(completeBytes.')));  % 按换行分成字符串数组。

            % 一批字节可能包含多行，全部解析，避免丢弃已到达的数据。
            for n = 1:numel(lines)  % 逐行解码。
                values = sscanf(strtrim(lines(n)), "%f,%f,%f,%f,%f");  % 按遥测字段格式提取数字。
                if numel(values) == 5  % 只接收恰好五个字段的记录。
                    errors(end+1) = values(1); %#ok<SAGROW>  % 第一列是线位误差。
                    steers(end+1) = values(2); %#ok<SAGROW>  % 第二列是转向指令。
                    bases(end+1) = values(3); %#ok<SAGROW>  % 第三列是基础速度。
                    leftCmds(end+1) = values(4); %#ok<SAGROW>  % 第四列是左轮指令。
                    rightCmds(end+1) = values(5); %#ok<SAGROW>  % 第五列是右轮指令。
                end
            end
        end

        % base=0 表示等待、终点或丢线停车；这些样本不能当作正常响应。
        valid = bases > 0;  % 只对基础速度为正的样本评分。
        validCount = nnz(valid);  % 统计可用样本数。

        if validCount < 20  % 样本太少时不参与排名。
            cost = Inf;  % 用无穷大标记无效评分。
            meanAbsError = Inf;  % 缺少可靠位置统计。
            meanDeltaError = Inf;  % 缺少可靠变化量统计。
        else  % 样本足够时计算指标。
            e = errors(valid);  % 提取有效误差。
            meanAbsError = mean(abs(e));  % 平均绝对误差反映偏离程度。
            meanDeltaError = mean(abs(diff(e)));  % 相邻误差变化量反映摆动程度。

            % 第一项要求贴线，第二项抑制左右摆动。
            cost = meanAbsError + 0.25 * meanDeltaError;  % 综合偏离与抖动，越小越好。
        end

        result(row,:) = [kp, ki, kd, cost, meanAbsError, ...  % 记录本组增益和评分。
                         meanDeltaError, validCount];  % 同时保留变化量及样本数。

        fprintf("[%2d/%2d] KP=%3d KD=%3d  有效=%3d  误差=%.2f  评分=%.2f\n", ...  % 输出当前测试进度。
            row, size(result,1), kp, kd, validCount, meanAbsError, cost);  % 按占位符顺序传入本组统计。
    end
end

%% 3. 输出并发送最佳参数
validRows = isfinite(result(:,4));  % 排除无穷和非数值评分。
if ~any(validRows)  % 如果所有组都无效。
    error(["没有得到有效测试数据。请先确认遥测中的 base、left_cmd、", ...  % 停止搜索并提示检查通信。
           "right_cmd 不再全部为 0，并检查循迹传感器是否压在黑线上。"]);  % 提示检查驱动命令和探头。
end

validResult = result(validRows,:);  % 只保留有效候选项。
[~, bestIndex] = min(validResult(:,4));  % 找到评分最低的行号。
best = validResult(bestIndex,:);  % 取出最佳参数和统计。

fprintf("\n候选最佳 Q8 参数：KP=%d，KI=%d，KD=%d\n", ...  % 打印可下发的整数增益。
    best(1), best(2), best(3));  % 按比例积分微分顺序显示。
fprintf("实际参数：Kp=%.5f，Ki=%.5f，Kd=%.5f\n", ...  % 显示实际增益。
    best(1)/256, best(2)/256, best(3)/256);  % Q8整数除以256即实际值。

writeline(s, sprintf("KP=%d", round(best(1))));  % 下发最佳比例参数。
writeline(s, sprintf("KI=%d", round(best(2))));  % 下发最佳积分参数。
writeline(s, sprintf("KD=%d", round(best(3))));  % 下发最佳微分参数。

% 保存结果，便于后续画图和比较不同赛道测试。
if ~exist("results", "dir")  % 检查输出目录。
    mkdir("results");  % 首次运行时建目录。
end
timestamp = datestr(now, "yyyymmdd_HHMMSS");  % 用日期时间区分测试批次。
resultFile = fullfile("results", "pid_search_" + timestamp + ".csv");  % 构造完整文件名。
writematrix(result, resultFile);  % 将所有候选项保存为CSV。
fprintf("完整搜索结果已保存到：%s\n", resultFile);  % 报告保存位置。

%% 4. 画出各组评分
figure("Name", "循迹 PID 自动搜索");  % 创建图窗。
scatter3(validResult(:,1), validResult(:,3), validResult(:,4), 70, validResult(:,4), "filled");  % 用点的位置和颜色比较评分。
xlabel("KP_Q8"); ylabel("KD_Q8"); zlabel("评分（越低越好）");  % 标出两个搜索维度和评分。
title("实车循迹 PD 网格搜索"); grid on; colorbar;  % 打开网格及颜色刻度。

function clearSerial(s)  % 定义清理回调。
    if isvalid(s)  % 先检查对象是否有效。
        clear s;  % 释放函数局部引用，工作区仍可能持有串口。
    end
end
