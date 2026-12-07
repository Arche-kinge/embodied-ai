# Linux for ROS 2 复习

> 早期草稿：ROS 2 开发需要的 Linux 基础清单。

## 关键要点

- 文件系统与权限：路径、
wx、chmod、sudo 的边界。
- 进程与网络：ps/top、ss、端口占用、防火墙。
- Shell：管道、重定向、grep/sed/awk 处理日志。
- 环境变量：source setup.bash、ROS_DOMAIN_ID、LD_LIBRARY_PATH。

完整教材：[[03-编程与开发基础/01-Linux/Linux文件系统与权限]]、[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]、[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]。
## 备注

- ROS 2 多机通信先查 ROS_DOMAIN_ID 与防火墙。
- 编译失败先看 log/latest_build 的第一个错误。
