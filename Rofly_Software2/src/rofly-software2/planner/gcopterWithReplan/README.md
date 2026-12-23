运行： 

    roslaunch gcopter global_planning.launch

在gcopter的基础上加上了：
1. 地图改为从外面收
2. 前端规划加上角度
3. 后端minco加上角度
4. 剪切前端路径避免过多的求走廊（解决分段错误bug）
5. 接伪仿真环境
6. 加状态机，加重规划逻辑
7. 改energy的权重
8. 给的目标点在地图外面的问题
9. trigger replan from odom 从当前odom重规划


### 接收地图
详见mapmsgs::mapodom消息，接收建图时机器人的位置odom（一般认为是地图的中心点），以及地图的点云  
地图大小详见global_planning.yaml/MapBound，表示为以odom为中心的立方体。消息名为MapOdomTopic参数
