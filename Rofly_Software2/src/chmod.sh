#!/bin/bash
#!/bin/bash

# 要添加的目标行
TARGET_LINE="fast ALL=(ALL) NOPASSWD: /bin/chmod"

# 检查 sudoers 文件中是否已经包含该行
if sudo grep -Fxq "$TARGET_LINE" /etc/sudoers; then
    echo "该语句已存在，无需添加。"
else
    echo "$TARGET_LINE" | sudo tee -a /etc/sudoers
    echo "已成功添加语句。"
fi

