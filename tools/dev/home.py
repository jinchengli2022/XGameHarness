"""Standalone project home, separate from session stop/close."""
import argparse
from pathlib import Path
import sys
from bright2.adapters.ex001.vendor import load_vendor, require_no_launcher

def main(argv=None):
    parser = argparse.ArgumentParser(description="项目 home：双臂=0，lift=0.40 m，head pitch=0.24/yaw=0；默认实际执行")
    parser.add_argument("--dry-run", action="store_true", help="只校验厂商脚本，不创建 ROS 节点或发送命令")
    parser.add_argument("--preview", action="store_true", help="连接机器人，只读规划和接口预检，不运动")
    parser.add_argument("--solution", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    try:
        load_vendor()
        if args.dry_run:
            print("版本预检通过：双臂=0，lift=0.40 m，head pitch=0.24/yaw=0；未创建 ROS 节点、未运动。")
            return 0
        require_no_launcher()
        if args.solution is None or args.output is None:
            raise ValueError("请通过 tools/dev/home_robot.sh 启动，以传入本地参数和记录目录")
        from bright2.adapters.ex001.home_trial import run
        return run(args)
    except KeyboardInterrupt:
        print("回零流程被中断，未确认完成。", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"回零失败：{exc}", file=sys.stderr)
        return 1

if __name__ == "__main__":
    raise SystemExit(main())
