function ranked = offline_line_pd()
% 无需串口或额外工具箱。单位为 mm、s、rad。输出为每10ms调用的离散Q8增益。
% 只模拟普通循迹；轮速响应、传感器间距和摩擦为估计值。
[kp,kd]=ndgrid([128 144 160 176 180 192],[32 48 64 80 96]);
kp=kp(:); kd=kd(:); worst=zeros(size(kp));
for speed=[170 300]
 for lag=[0.06 0.13]
  for initial=[-14 14]
   y=initial+zeros(size(kp)); yaw=0*y; rate=yaw; prev=yaw; filt=yaw;
   steer=yaw; cost=yaw; oldCmd=yaw;
   for n=1:650
    % 前排离底盘中心120mm；将窄线位置量化为五路读数。
    offset=y+120*sin(yaw);
    error=100*max(-2,min(2,round(offset/15)));
    raw=max(-80,min(80,floor((kp.*error+kd.*(error-prev))/256)));
    filt=floor((224*raw+32*filt)/256);
    cmd=fix(filt/2)+fix(error/5); cmd(error==0)=0;
    steer=(steer+cmd)/2;
    % 差速运动学：角速度=左右轮线速度差/150mm轮距。
    rate=rate+0.01/lag*(-2*0.9*steer/150-rate);
    curvature=double(n>150 && n<350)/600-double(n>390 && n<520)/600;
    yaw=yaw+0.01*(rate-speed*curvature);
    y=y+0.01*speed*sin(yaw);
    cost=cost+abs(y)+0.25*abs(cmd-oldCmd)+3*max(0,abs(offset)-30);
    oldCmd=cmd; prev=error;
   end
   worst=max(worst,cost/650);
  end
 end
end
ranked=sortrows(table(kp,zeros(size(kp)),kd,worst,'VariableNames', ...
 {'KpQ8','KiQ8','KdQ8','WorstScore'}),'WorstScore');
disp(ranked(1:5,:));disp('Previous firmware baseline:');
disp(ranked(ranked.KpQ8==180 & ranked.KdQ8==80,:));
end
