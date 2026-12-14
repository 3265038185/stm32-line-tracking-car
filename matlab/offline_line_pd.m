function ranked = offline_line_pd()  % 离线估算各组增益最坏情况下的表现。
% 无需串口或额外工具箱。单位为 mm、s、rad。输出为每10ms调用的离散Q8增益。
% 只模拟普通循迹；轮速响应、传感器间距和摩擦为估计值。
[kp,kd]=ndgrid([128 144 160 176 180 192],[32 48 64 80 96]);  % 枚举比例与微分系数的全部组合。
kp=kp(:); kd=kd(:); worst=zeros(size(kp));  % 展平为列向量并为每组初始化最差分数。
for speed=[170 300]  % 比较两种车速，单位毫米每秒。
 for lag=[0.06 0.13]  % 比较快慢两种响应时间，单位秒。
  for initial=[-14 14]  % 从左右各偏十四毫米开始测试。
   y=initial+zeros(size(kp)); yaw=0*y; rate=yaw; prev=yaw; filt=yaw;  % 初始化横向位置、航向、角速度和控制器历史。
   steer=yaw; cost=yaw; oldCmd=yaw;  % 清零转向状态、损失和旧指令。
   for n=1:650  % 模拟650拍，每拍十毫秒。
    % 前排离底盘中心120mm；将窄线位置量化为五路读数。
    offset=y+120*sin(yaw);  % 根据探头前伸距离估算探头处的横向偏差。
    error=100*max(-2,min(2,round(offset/15)));  % 按十五毫米间距量化为五个位置等级。
    raw=max(-80,min(80,floor((kp.*error+kd.*(error-prev))/256)));  % 用Q8比例和差分求转向，再限幅至正负80。
    filt=floor((224*raw+32*filt)/256);  % 新值权重224，上一拍权重32，两者之和为256。
    cmd=fix(filt/2)+fix(error/5); cmd(error==0)=0;  % 合并反馈与直接纠偏，居中时取消转向。
    steer=(steer+cmd)/2;  % 平均当前指令和历史转向以模拟响应滞后。
    % 差速运动学：角速度=左右轮线速度差/150mm轮距。
    rate=rate+0.01/lag*(-2*0.9*steer/150-rate);  % 按轮距和一阶响应更新角速度。
    curvature=double(n>150 && n<350)/600-double(n>390 && n<520)/600;  % 用正负曲率生成两个方向相反的弯道。
    yaw=yaw+0.01*(rate-speed*curvature);  % 对车辆和路线之间的角速度差积分。
    y=y+0.01*speed*sin(yaw);  % 用当前速度的横向分量更新侧向位移。
    cost=cost+abs(y)+0.25*abs(cmd-oldCmd)+3*max(0,abs(offset)-30);  % 累加横向误差、指令突变及超出探头范围的惩罚。
    oldCmd=cmd; prev=error;  % 保存本拍指令和误差供下一拍差分。
   end
   worst=max(worst,cost/650);  % 逐组保留所有工况中最大的平均损失。
  end
 end
end
ranked=sortrows(table(kp,zeros(size(kp)),kd,worst,'VariableNames', ...  % 将候选增益和得分整理成表。
 {'KpQ8','KiQ8','KdQ8','WorstScore'}),'WorstScore');  % 按最坏工况评分排序。
disp(ranked(1:5,:));disp('Previous firmware baseline:');  % 打印排名靠前的五组。
disp(ranked(ranked.KpQ8==180 & ranked.KdQ8==80,:));  % 对照原参数的离线表现。
end
