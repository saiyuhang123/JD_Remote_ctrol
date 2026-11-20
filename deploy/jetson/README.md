# Jetson 现场配置

这里保存本车的 CAN 开机初始化和串口规则，目录结构对应系统根目录。CAN 按当前 USB 插口识别底盘和灵巧手，云台串口按 USB 转接器序列号识别。

恢复时按对应路径安装文件，并保留 `/usr/local/sbin/kybot-can-init` 的执行权限。安装后运行以下命令启用 CAN 开机服务并加载串口规则。

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now kybot-can-init.service
sudo udevadm control --reload-rules
```

串口规则会在对应转接器重新插入或系统开机时应用。
