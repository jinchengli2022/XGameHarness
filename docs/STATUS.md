# 当前状态

更新日期：2026-11-28。真机目录 `/home/xr/workspace/BRIGHT2`。

## 核心原子能力裁剪

- 清理前基线已提交 fd60e08；直接在 xr 修改。保留 15 个可用原子能力与通用安全检查，删除 8 个空业务接口和 5 个 legacy 目录条目。
- 拆出厂商加载/互斥、配置路径、轨迹准备与身体链变换；删除旧 Wall-X 手动推理源码及安装工具、ArUco/往复/双轴/独立腕部实验。保留键盘、标定、只读定位预览及项目 home。
- 合并任务参考说明，删除冗余任务声明和历史重复文档；旧代码/资料均可在基线提交查看。未修改私有配置、活动 overlay、厂商服务，未执行机器人动作。
- 清理前 229 项测试有 1 项错误：严格目录检查拒绝新生成的 graphify-out/；其余测试通过。本轮将生成物纳入忽略并允许其存在，仍保留运行时依赖边界检查。
- 清理后 `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`：**172 项通过、无跳过**，日志 `.build/core-cleanup/final-tests.log`。对比原 229 项，移除退役功能的 58 项测试，新增独立轨迹非活动臂检查 1 项；保留闭合后持物直线、双臂路由、反馈/限位、停止/关闭、超时/请求去重，以及真实厂商函数离线回归。
- 目录检查、能力生成 --check、Python compileall、全部保留 shell 的 bash -n、git diff --check 通过；list 输出 15 个 available 接口；doctor 返回 succeeded、hardware_commands_sent=false，容器仍为 v00.13.16_bright。没有建立机器人控制会话、定位请求或实机动作。
- 工作期间 xr 曾返回只读文件系统并断开 SSH，重连后 /proc/uptime 约 32 秒，根挂载为 rw，工作区写入检查成功；本次任务未发起重启、重挂载或服务控制。恢复后完成上述离线验证，仍需现场独立确认机器运行状态。
- 既有白骰 pose_unavailable、同步反馈和标定物理精度问题未因此修复；离线通过不代表实机验收。旧 graphify-out 已标记 .needs_update，不应用它判断当前代码。

- 保留工具改为显式 tools/dev 与 tools/calibration 包，避免容器中同名第三方包遮蔽。尝试独立 home 的 --dry-run 包装入口时互斥锁被占用，退出 75，未执行版本加载或任何运动；未解除锁、终止持锁进程或绕过门禁。日志 .build/core-cleanup/home-dry-run.log。
