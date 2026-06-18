%%
figure(1)
plot(time,result(:,1));
xlabel('Time [s]');
ylabel('x [m]');
grid on;

figure(2)
plot(time,result(:,2));
xlabel('Time [s]');
ylabel('z [m]');
grid on;

figure(3)
plot(time,result(:,3));
xlabel('Time [s]');
ylabel('Angular position1 [rad]');
grid on;

figure(4)
plot(time,result(:,4));
xlabel('Time [s]');
ylabel('Angular position2 [rad]');
grid on;

figure(5)
plot(time,result(:,5));
xlabel('Time [s]');
ylabel('dx [m]');
grid on;

figure(6)
plot(time,result(:,6));
xlabel('Time [s]');
ylabel('dz [m]');
grid on;

figure(7)
plot(time,result(:,7));
xlabel('Time [s]');
ylabel('dtheta1 [rad]');
grid on;

figure(8)
plot(time,result(:,8));
xlabel('Time [s]');
ylabel('dtheta2 [rad]');
grid on;

figure(9)
plot(time,result(:,3)+result(:,4)-2*phi);
xlabel('Time [s]');
ylabel('debug [rad]');
grid on;

%% アニメーション
ii = 1;
for i = 1:length(time)
    if time(i) >= 0.001*(ii-1)
        Time(ii) = time(i);
        Result(ii,:) = result(i,:);
        ii = ii + 1;
    end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    M_temp = get_M(result(i,:));
    q_temp=result(i,1:4);
    dq_temp=result(i,5:8);
%    E_temp(i) =(1/2)*dq_temp*M_temp*dq_temp'+(mh+2*m)*g*(q_temp(2)+L*cos(q_temp(3)))-m*b*g*cos(q_temp(4));    
    E_temp(i) =(1/2)*dq_temp*M_temp*dq_temp' + m*g*(q_temp(2) + a*cos(q_temp(3))) + mh*g*(q_temp(2) + L*cos(q_temp(3))) + m*g*(q_temp(2) + L*cos(q_temp(3)) - b*cos(q_temp(4)));
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%        
    
end

figure(10)
plot(time,E_temp);
xlabel('Time [s]');
ylabel('debug [rad]');
grid on;

%[x,z,theta,dx,dz,dtheta]

x=zeros(length(Time),8);
y=zeros(length(Time),8);
for i=1:length(Time)
    x0(i) = Result(i,1)+L*sin(Result(i,3));% 腰mh x座標
    x(i,1) = Result(i,1)+a*sin(Result(i,3));% 支持脚重心m x座標
    x(i,2) = Result(i,1)+L*sin(Result(i,3))-b*sin(Result(i,4));% 遊脚重心m x座標
    x(i,3) = Result(i,1);% 支持脚 x座標
    x(i,4) = Result(i,1)+L*sin(Result(i,3))-2*b*sin(Result(i,4));% 遊脚 x座標

    y0(i) = Result(i,2)+L*cos(Result(i,3));% 腰mh z座標
    y(i,1) = Result(i,2)+a*cos(Result(i,3));% 支持脚重心m z座標
    y(i,2) = Result(i,2)+L*cos(Result(i,3))-b*cos(Result(i,4));% 遊脚重心m z座標
    y(i,3) = Result(i,2);% 支持脚 z座標
    y(i,4) = Result(i,2)+L*cos(Result(i,3))-2*b*cos(Result(i,4));% 遊脚 z座標

%    x0(i) = Result(i,1)+(L-R)*sin( Result(i,3) );
    %脚先端
%    x(i,1) = Result(i,1)-R*sin(Result(i,3));
%    x(i,2) = x0(i) -L*sin(Result(i,4));    
%    z0(i) = Result(i,2)+(L-R)*cos( Result(i,3) );
    %脚先端
%    z(i,1) = Result(i,2)-R*cos(Result(i,4));
%    z(i,2) = z0(i) -L*cos( Result(i,4) );
end
figure(11)

%    plot0 = plot([-(x0(1)+5)*cos(phi) (x0(end)+5)*cos(phi)],[(x0(1)+5)*sin(phi) -(x0(end)+5)*sin(phi)],'k','linewidth',2);hold on;
    plot0 = plot([-(x0(1)+100)*cos(phi) (x0(end)+100)*cos(phi)],[(x0(1)+100)*sin(phi) -(x0(end)+100)*sin(phi)],'k','linewidth',2);hold on;% 地面  
    plot1 = plot([x(1,1) x0(1)],[y(1,1) y0(1)],'r','linewidth',2.5);hold on;% 支持脚重心⇔腰
    plot2 = plot([x0(1) x(1,2)],[y0(1) y(1,2)],'b','linewidth',2);hold on;% 遊脚重心⇔腰    
    plot3 = plot([x(1,1) x(1,3)],[y(1,1) y(1,3)],'r','linewidth',2.5);hold on;% 支持脚重心⇔支持脚先端
    plot4 = plot([x(1,2) x(1,4)],[y(1,2) y(1,4)],'b','linewidth',2);hold on;% 遊脚重心⇔遊脚先端
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    plot5 = plot(Result(1,1)+R*sin(Result(1,3))+R*cos(3.64-Result(1,3):0.01:5.78-Result(1,3)), ...
                 Result(1,2)+R*cos(Result(1,3))+R*sin(3.64-Result(1,3):0.01:5.78-Result(1,3)),'r','linewidth',2);hold on;
    plot6 = plot(x0(1)-(L-R)*sin(Result(1,4))+R*cos(3.64-Result(1,4):0.01:5.78-Result(1,4)), ...
                 y0(1)-(L-R)*cos(Result(1,4))+R*sin(3.64-Result(1,4):0.01:5.78-Result(1,4)),'b','linewidth',2);hold on;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    axis equal;
    set(gca,'drawmode','fast');
    ii = 1;
for i=1:10:length(Time)
%for i=1:3:length(Time)    
%    axis([x0(i)-2.0,x0(i)+2.0,-x0(i)*tan(phi)-0.6,-x0(i)*tan(phi)+2.4]);
    axis([x0(i)-0.8,x0(i)+0.8,-x0(i)*tan(phi)-0.2,-x0(i)*tan(phi)+1.2]);
    set(gcf,'Color','k');
    set(plot1,'Xdata',[x(i,1) x0(i)],'Ydata',[y(i,1) y0(i)],'EraseMode','normal');
    set(plot2,'Xdata',[x0(i) x(i,2)],'Ydata',[y0(i) y(i,2)],'EraseMode','normal');    
    set(plot3,'Xdata',[x(i,1) x(i,3)],'Ydata',[y(i,1) y(i,3)],'EraseMode','normal');
    set(plot4,'Xdata',[x(i,2) x(i,4)],'Ydata',[y(i,2) y(i,4)],'EraseMode','normal');
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    set(plot5,'Xdata',Result(i,1)+R*sin(Result(i,3))+R*cos(3.64-Result(i,3):0.01:5.78-Result(i,3)), ...
              'Ydata',Result(i,2)+R*cos(Result(i,3))+R*sin(3.64-Result(i,3):0.01:5.78-Result(i,3)),'EraseMode','normal');
    set(plot6,'Xdata',x0(i)-(L-R)*sin(Result(i,4))+R*cos(3.64-Result(i,4):0.01:5.78-Result(i,4)), ...
              'Ydata',y0(i)-(L-R)*cos(Result(i,4))+R*sin(3.64-Result(i,4):0.01:5.78-Result(i,4)),'EraseMode','normal');
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    title(sprintf('Time = %f[sec]',Time(i)),'Color','w');
    drawnow;
    movie(ii) = getframe(gcf);
    ii = ii+1;
end

dat=[time, result];
dat=downsample(dat,10);
xlswrite('result.xlsx',dat)
dat2=[result2(:,1), result2(:,2)];
dat2=downsample(dat2,10);
xlswrite('result.xlsx',dat2,'Sheet2')

result_add;

%movie2avi(movie,'movie.avi','FPS',25,'QUALITY',100,'COMPRESSION','None');    % AVIファイル
%disp('保存終了');