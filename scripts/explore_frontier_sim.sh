#!/usr/bin/env bash
# Explorer-2D + TurtleBot3 仿真：占用栅格前沿探索 (frontier_exploration)
# 用法:
#   bash scripts/explore_frontier_sim.sh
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

# ============== frontier 探索节点 ==============
new_win "frontier" "ros2 run frontier_exploration frontier_planner --ros-args -p use_sim_time:=true"

echo "已在 tmux 会话 '$SESSION' 中启动全部节点 (探索算法: frontier_exploration)。"
echo "查看输出: tmux attach -t $SESSION   (Ctrl-b n/p 切换窗口, Ctrl-b d 退出)"
echo "全部停止: tmux kill-session -t $SESSION"