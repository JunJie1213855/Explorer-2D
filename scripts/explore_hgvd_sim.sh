#!/usr/bin/env bash
# Explorer-2D + TurtleBot3 仿真：HGVD 拓扑探索
# 用法:
#   bash scripts/explore_hgvd_sim.sh
#   bash scripts/explore_hgvd_sim.sh params_file:=/绝对路径/params.yaml
# 查看输出: tmux attach -t explore_sim   (Ctrl-b n/p 切换窗口, Ctrl-b d 退出)
# 停止全部: tmux kill-session -t explore_sim

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
NAV2_PARAMS="$WORKSPACE_ROOT/scripts/nav2_config.yaml"
SLAM_PARAMS="$WORKSPACE_ROOT/scripts/slam_toolbox_config.yaml"

SESSION=explore_sim

tmux kill-session -t "$SESSION" 2>/dev/null
killall -9 gzserver gzclient 2>/dev/null

# 每个窗口：进工作空间 -> source -> 启动节点；节点退出后保留 shell 方便看报错
new_win() { # new_win <窗口名> <命令>
  tmux new-window -t "$SESSION" -n "$1" \
    "bash -c 'cd $WORKSPACE_ROOT && source install/setup.bash && $2; exec bash'"
}

# ============== Gazebo TurtleBot3 世界 ==============
tmux new-session -d -s "$SESSION" -n "Gazebo" \
  "bash -c 'cd $WORKSPACE_ROOT && source install/setup.bash && export TURTLEBOT3_MODEL=burger && ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py; exec bash'"

# ============== SLAM Toolbox 建图 ==============
new_win "slam_toolbox" "ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=$SLAM_PARAMS"

# ============== Nav2 导航栈 ==============
new_win "Nav2" "ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True params_file:=$NAV2_PARAMS"

# ============== RViz 可视化 ==============
new_win "RViz" "ros2 launch nav2_bringup rviz_launch.py"

# ============== HGVD 探索节点 ==============
# HGVD 的净距阈值要小于等于 Nav2 的 robot_radius(0.12m)，否则当前格会被判为“离障碍物太近”，反复后退/前进。
new_win "HGVD" "ros2 launch hgvd_exploration explore.launch.py use_sim_time:=true rviz:=true obstacle_clearance_m:=0.10 $*"

echo "已在 tmux 会话 '$SESSION' 中启动全部节点 (探索算法: HGVD)。"
echo "查看输出: tmux attach -t $SESSION   (Ctrl-b n/p 切换窗口, Ctrl-b d 退出)"
echo "全部停止: tmux kill-session -t $SESSION"
