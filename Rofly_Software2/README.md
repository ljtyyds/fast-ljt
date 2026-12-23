# Rofly Software2 Dev

## 程序部署
### 脚本部署
1. 执行脚本`deployment.sh`
2. 终端显示需要密码（password）时输入`fast`
## 程序启动
1. 点击收藏栏ROFLY logo一键启动
2. 手动启动
    ```bash
    cd Rofly_Software2/src
    python3 rofly_start.py
    ```
3. terminator分屏启动（不绑定cpu）
    ```bash
    cd Rofly_Software2/src
    ./start.sh
    ```

## 操作备注
1. 退出GUI全屏：`Alt + F4`，该操作将直接关闭网页GUI，要重新启动需手动启动脚本：`web_rviz.sh`