%%
figure(1)

plot(time,result(:,3),time,result(:,4),time,result(:,5),time,result(:,6));
legend('th1','th2','th3','th4');
xlabel('Time [s]');
ylabel('Angular position [rad]');
grid on;

figure(2)

%subplot(2,1,2);
plot(time,result(:,9),time,result(:,10),time,result(:,11),time,result(:,12));
legend('dth1','dth2','dth3','dth4');
xlabel('Time [s]');
ylabel('Angular velocity [rad]');
grid on;

figure(3)
plot(time,lambda(:,2),time,lambda(:,4));
legend('lambda2','lambda4');
xlabel('Time [s]');
ylabel('reaction force [rad]');
grid on;

figure(4)
plot(result(:,3),result(:,9));
xlabel('th1 [rad]');
ylabel('dth1 [rad/s]');
grid on;

figure(5)
plot(time,result(:,1),time,result(:,2));
xlabel('time [s]');
grid on;

figure(6)
plot(time,result(:,3)-result(:,4),time,result(:,4)-result(:,5),time,result(:,5)-result(:,6));
legend('th1-th2','th2-th3','th3-th4');
xlabel('time [s]');
ylabel('output of control [rad]');
grid on;

figure(7)
plot(time,orbit(:));
xlabel('time [s]');
ylabel('orbit [rad]');
grid on;

figure(8)
plot(time,input(:,1),time,input(:,2),time,input(:,3));
xlabel('time [s]');
ylabel('input[N]');
grid on;

figure(9)
plot(time,result(:,2)+L1*cos(result(:,3))+L2*cos(result(:,4))-L2*cos(result(:,5))-(L1-R)*cos(result(:,6))-R);
xlabel('time [s]');
ylabel('Lowest point of Leg2[m]');

%% アニメーション

ii = 1;
for i = 1:length(time)
    if time(i) >= 0.001*(ii-1)
        Time(ii) = time(i);
        Result(ii,:) = result(i,:);
        ii = ii + 1;
    end
end
   
x=zeros(length(Time),4);
y=zeros(length(Time),4);

for i=1:length(Time)
    
    q1 = Result(i, 3);
    q2 = Result(i, 4);
    q3 = Result(i, 5);
    q4 = Result(i, 6);

    xh(i) = Result(i,1)+L1*sin(q1)+L2*sin(q2);
    x(i,1) = Result(i,1);
    x(i,2) = Result(i,1)+L1*sin(q1);
    x(i,3) = xh(i)-L2*sin(q3);
    x(i,4) = xh(i)-L2*sin(q3)-L1*sin(q4);
    
    yh(i) = Result(i,2)+L1*cos(q1)+L2*cos(q2);
    y(i,1) = Result(i,2);
    y(i,2) = Result(i,2)+L1*cos(q1);
    y(i,3) = yh(i)-L2*cos(q3);
    y(i,4) = yh(i)-L2*cos(q3)-L1*cos(q4);
end

figure(10)

    plot0 = plot([ -5.0 20.0 ],[0 0],'k','linewidth',2);hold on;
    plot1 = plot([x(1,1) x(1,2)],[y(1,1) y(1,2)],'r','linewidth',2.5);hold on;
    plot2 = plot([x(1,2) xh(1)],[y(1,2) yh(1)],'r','linewidth',2.5);hold on;
    plot3 = plot([xh(1) x(1,3)],[yh(1) y(1,3)],'b','linewidth',2);hold on;
    plot4 = plot([x(1,3) x(1,4)],[y(1,3) y(1,4)],'b','linewidth',2);hold on;
    plot5 = plot(xh(1)-L2*sin(Result(1,4))-(L1-R)*sin(Result(1,3))+R*cos(4.45-Result(1,3):0.01:5.0-Result(1,3)), ...
                 yh(1)-L2*cos(Result(1,4))-(L1-R)*cos(Result(1,3))+R*sin(4.45-Result(1,3):0.01:5.0-Result(1,3)),'r','linewidth',2);hold on; 
    plot6 = plot(xh(1)-L2*sin(Result(1,5))-(L1-R)*sin(Result(1,6))+R*cos(4.45-Result(1,6):0.01:5.0-Result(1,6)),...
                 yh(1)-L2*cos(Result(1,5))-(L1-R)*cos(Result(1,6))+R*sin(4.45-Result(1,6):0.01:5.0-Result(1,6)),'b','linewidth',2);
    plot7 = plot(x(1,2),y(1,2),'or','linewidth',2);
    plot8 = plot(xh(1),yh(1),'ob','linewidth',2);
    plot9 = plot(x(1,3),y(1,3),'ob','linewidth',2);
    
    axis equal;
    set(gca,'drawmode','fast');
    
    ii = 1;
for i=1:10:length(Time)
    axis([xh(i)-0.7,xh(i)+0.7,-0.1,1.25]);
    set(gcf,'Color','k');
    set(plot1,'Xdata',[x(i,1) x(i,2)],'Ydata',[y(i,1) y(i,2)],'EraseMode','normal');
    set(plot2,'Xdata',[x(i,2) xh(i)],'Ydata',[y(i,2) yh(i)],'EraseMode','normal');
    set(plot3,'Xdata',[xh(i) x(i,3)],'Ydata',[yh(i) y(i,3)],'EraseMode','normal');
    set(plot4,'Xdata',[x(i,3) x(i,4)],'Ydata',[y(i,3) y(i,4)],'EraseMode','normal');
    set(plot5,'Xdata',xh(i)-L2*sin(Result(i,4))-(L1-R)*sin(Result(i,3))+R*cos(4.45-Result(i,3):0.01:5.0-Result(i,3)), ...
              'Ydata',yh(i)-L2*cos(Result(i,4))-(L1-R)*cos(Result(i,3))+R*sin(4.45-Result(i,3):0.01:5.0-Result(i,3)),'EraseMode','normal');
    set(plot6,'Xdata',xh(i)-L2*sin(Result(i,5))-(L1-R)*sin(Result(i,6))+R*cos(4.45-Result(i,6):0.01:5.0-Result(i,6)),...
              'Ydata',yh(i)-L2*cos(Result(i,5))-(L1-R)*cos(Result(i,6))+R*sin(4.45-Result(i,6):0.01:5.0-Result(i,6)),'EraseMode','normal');
    set(plot7,'Xdata',x(i,2),'Ydata',y(i,2),'EraseMode','normal');
    set(plot8,'Xdata',xh(i),'Ydata',yh(i),'EraseMode','normal');
    set(plot9,'Xdata',x(i,3),'Ydata',y(i,3),'EraseMode','normal');
   
    title(sprintf('Time = %f[sec]',Time(i)),'Color','w');
    drawnow;
    movie(ii) = getframe(gcf);
    ii = ii+1;
end

 movie2avi(movie,'movie.avi','FPS',25,'QUALITY',100,'COMPRESSION','None');    % AVIファイル
 
 disp('保存終了');
